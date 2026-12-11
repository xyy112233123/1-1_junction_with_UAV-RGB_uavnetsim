#!/usr/bin/env python3
"""Verify identical offers and every terminal replay result independently."""
import argparse
import hashlib
import json
from pathlib import Path
from replay import COMMANDS, dump, load_trace, readlines


def audit(directory):
    request=json.loads((directory/'request.json').read_text())
    meta,rows=load_trace(Path(request['trace']));messages={};submission=hashlib.sha256()
    for row in rows:
        for m in row['messages']:
            messages[m['id']]=(row['time_s'],m)
            submission.update(json.dumps({'time_s':row['time_s'],'message':m},sort_keys=True,allow_nan=False).encode()+b'\n')
    checks=[]
    for seed in request['seeds']:
        for backend in ['application','uavnetsim','outage']:
            root=directory/f'seed{seed}-{backend}';errors=[]
            if not (root/'result.json').exists():
                checks.append({'case':root.name,'passed':False,'errors':['missing result']});continue
            r=json.loads((root/'result.json').read_text());events=readlines(root/'events.jsonl')
            if r['trace_sha256']!=meta['trace_sha256'] or r['submitted_sha256']!=submission.hexdigest():errors.append('different replay input')
            ids=[e['id'] for e in events]
            if len(set(ids))!=len(ids) or set(ids)!=set(messages):errors.append('missing or duplicate terminal results')
            delivered=timely=0
            for e in events:
                if e['id'] not in messages:continue
                send,m=messages[e['id']]
                if abs(e['send_s']-send)>1e-6 or e['network_time_s']<send-1e-6 or e['available_s']<e['network_time_s']-1e-6:errors.append('invalid event clock')
                if abs(e['latency_s']-(e['available_s']-send))>1e-6:errors.append('invalid latency')
                if e['status']=='delivered':
                    delivered+=1
                    if e['network_status']!='delivered' or e['available_s']>m['expires_s']+1e-6:errors.append('delivery not gated by RF/TTL')
                expected=e['status']=='delivered' and m['kind'] in COMMANDS and e['available_s']<=m['command_deadline_s']+1e-6 and e['available_s']<=meta['duration_s']+1e-6
                timely+=int(expected)
                if e['timely_command_opportunity']!=expected:errors.append('incorrect command opportunity')
            if r['offered']!=len(messages) or r['delivered']!=delivered or r['timely_command_opportunities']!=timely:errors.append('summary count mismatch')
            if backend=='outage' and delivered:errors.append('outage delivered')
            if backend=='application' and delivered!=len(messages):errors.append('ideal baseline lost traffic')
            checks.append({'case':root.name,'passed':not errors,'offered':len(messages),'verified_deliveries':delivered,'errors':errors})
    result={'passed':all(c['passed'] for c in checks),'trace_sha256':meta['trace_sha256'],'submission_sha256':submission.hexdigest(),'cases':checks,
        'scope':'identical position/traffic trace and recipient offers; no vehicle control or causal ACK execution during replay'}
    dump(directory/'audit.json',result);return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);args=p.parse_args()
    result=audit(args.directory);print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)
