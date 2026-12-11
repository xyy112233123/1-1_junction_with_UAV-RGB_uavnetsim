#!/usr/bin/env python3
"""Audit benchmark completeness, simulation duration, delivery gating, and cleanup."""
import argparse
import json
from pathlib import Path


def audit(directory):
    request=json.loads((directory/'request.json').read_text())
    cases=[];signatures={}
    for cars in request['cars']:
        for seed in request['seeds']:
            for backend in request['backends']:
                name=f'{cars}cars-seed{seed}-{backend}';root=directory/name;errors=[]
                if not (root/'result.json').exists():
                    cases.append({'case':name,'passed':False,'errors':['Missing result']});continue
                result=json.loads((root/'result.json').read_text());net=result['communication']
                rows=[json.loads(s) for s in (root/'communication.jsonl').read_text().splitlines()]
                frames=[json.loads(s) for s in (root/'frames.jsonl').read_text().splitlines()]
                expected=round(request['seconds']/.05)
                if len(frames)!=expected or [f['step'] for f in frames]!=list(range(1,expected+1)):
                    errors.append('Unexpected simulation frame count')
                if any(abs(f['elapsed_s']-f['step']*.05)>1e-6 for f in frames):errors.append('Invalid relative timestamps')
                if any(abs(b['world_s']-a['world_s']-.05)>1e-5 for a,b in zip(frames,frames[1:])):errors.append('World step not 50 ms')
                if result['status']!='passed' or result['errors'] or net.get('errors') or net.get('cleanup_errors'):errors.append('Run or cleanup errors')
                if not result['cleanup']['world_settings_restored'] or result['cleanup']['remaining_cars']:errors.append('World not restored')
                sent={r['message']['message_id']:r['message'] for r in rows if r['event']=='sent'}
                radio={r['message_id']:r for r in rows if r['event']=='network_result' and r['status']=='delivered'}
                seen=set()
                for row in rows:
                    if row['event']!='delivered':continue
                    identity=row['message_id']+'->'+row['destination'];m=sent[row['message_id']]
                    if identity in seen:errors.append('Duplicate delivery: '+identity)
                    seen.add(identity)
                    if row['sim_time_s']-m['sample_sim_time_s']>m['ttl_s']+1e-6:errors.append('Expired delivery: '+identity)
                    if row['sim_time_s']<m['send_sim_time_s']:errors.append('Delivery before send: '+identity)
                    if backend not in ('application','passive'):
                        event=radio.get(identity)
                        if event is None or not m['send_sim_time_s']<=event['ccsp_sim_time_s']<=row['sim_time_s']+1e-6:
                            errors.append('Missing/invalid radio gate: '+identity)
                if len(seen)!=net['delivered']:errors.append('Delivery count mismatch')
                if backend=='outage' and (seen or net['network_metrics']['delivered'] or net['application_acks'] or any(net[k] for k in ['vehicle_speed_applied','signal_timing_applied','drone_tasks_applied'])):
                    errors.append('Outage allowed delivery/control')
                spawn=[{k:e[k] for k in ['model','movement','in_road','in_lane','out_road','out_lane','spawn_sim_time_s','base_speed_difference_pct']} for e in result['traffic']['events'] if e['type']=='spawn']
                if result.get('fixed_demand'):
                    spawn=[{k:v for k,v in e.items() if k not in ('actor_id','type')} for e in result['traffic']['events'] if e['type']=='spawn']
                    if len(spawn)!=cars:errors.append('Incomplete fixed demand cohort')
                signatures[cars,seed,backend]=spawn
                cases.append({'case':name,'passed':not errors,'frames':len(frames),'deliveries_verified':len(seen),'peak_vehicles':net['max_live_vehicles'],'errors':errors})
    comparisons=[]
    for cars in request['cars']:
        for seed in request['seeds']:
            values=[signatures.get((cars,seed,b)) for b in request['backends']]
            comparisons.append({'cars':cars,'seed':seed,'identical_spawn_records_excluding_actor_ids':all(v==values[0] for v in values) and all(v is not None for v in values)})
    result={'passed':all(c['passed'] for c in cases),'cases':cases,'paired_spawn_checks':comparisons,
            'paired_comparison_ready':all(c['passed'] for c in cases) and all(c['identical_spawn_records_excluding_actor_ids'] for c in comparisons),
            'passed_scope':'case integrity only; paired_comparison_ready additionally requires matched spawn records',
            'scope':'matching demand is checked; trajectories and commands may diverge under closed-loop control'}
    (directory/'audit.json').write_text(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);args=p.parse_args()
    result=audit(args.directory);print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['passed'] else 1)
