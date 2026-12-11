#!/usr/bin/env python3
"""Freeze CCSP trajectories and recipient-expanded traffic, then replay without CARLA."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

from bridge import Worker, map_position

COMMANDS = {'vehicle.advice', 'signal.request', 'drone.task'}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def readlines(path):
    return [json.loads(s) for s in path.read_text().splitlines() if s.strip()]


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def export_trace(source, output):
    result = json.loads((source/'result.json').read_text())
    if result['status'] != 'passed':
        raise ValueError('Source run did not pass')
    frames = readlines(source/'frames.jsonl')
    if not frames or [f['step'] for f in frames] != list(range(1,len(frames)+1)):
        raise ValueError('Noncontiguous source frames')
    origin_time = frames[0]['world_s'] - .05
    radio_origin = result['communication']['radio_origin']
    static = result['communication']['radio_static_antennas_carla']
    drone = result['initial_drone']
    if len(drone) != 1:
        raise ValueError('Expected exactly one recorded drone')
    points = dict(static, drone_1=[*drone[0]['xyz'][:2], drone[0]['xyz'][2]+.3])
    fixed = {n:map_position(p,radio_origin) for n,p in points.items()}
    records = []
    for f in frames:
        t = round(f['elapsed_s'],6)
        if abs(f['world_s']-origin_time-t)>1e-5 or abs(t-f['step']*.05)>1e-6:
            raise ValueError('Source is not a 50 ms simulation trace')
        positions = dict(fixed)
        positions.update({'vehicle_'+str(v['actor_id']):map_position([*v['xyz'][:2],v['xyz'][2]+1.5],radio_origin) for v in f['vehicles']})
        records.append({'time_s':t,'positions':f.get('radio_positions',positions),'messages':[]})
    active = set(); identities = set()
    for event in readlines(source/'communication.jsonl'):
        if event['event']=='registered':active.add(event['node'])
        elif event['event'] in ('revoked','disconnected'):active.discard(event['node'])
        elif event['event']=='sent':
            msg = event['message'];t = msg['send_sim_time_s']-origin_time
            index = round(t/.05)-1
            if not 0<=index<len(records) or abs(records[index]['time_s']-t)>1e-5:
                raise ValueError('Message timestamp has no corresponding position frame')
            targets = sorted(active-{msg['source']}) if msg['destination']=='*' else [msg['destination']]
            for target in targets:
                identity=msg['message_id']+'->'+target
                if identity in identities:raise ValueError('Duplicate offered recipient message')
                identities.add(identity)
                if msg['source'] not in records[index]['positions'] or target not in records[index]['positions']:
                    raise ValueError('Missing position for offered endpoint: '+identity)
                records[index]['messages'].append({'id':identity,'source':msg['source'],'destination':target,
                    'kind':msg['type'],'length_bytes':len(json.dumps(msg,ensure_ascii=False).encode()),
                    'sample_s':msg['sample_sim_time_s']-origin_time,
                    'expires_s':msg['sample_sim_time_s']-origin_time+msg['ttl_s'],
                    'command_deadline_s':msg['payload'].get('deadline_sim_time_s',origin_time+1e9)-origin_time,
                    'original_message':msg})
    output.mkdir(parents=True,exist_ok=False)
    (output/'trace.jsonl').write_text(''.join(json.dumps(r,sort_keys=True,allow_nan=False)+'\n' for r in records))
    metadata={'schema':'ccsp.fixed-replay.v1','source':str(source.resolve()),'source_sha256':{n:digest(source/n) for n in ['result.json','frames.jsonl','communication.jsonl']},
        'trace_sha256':digest(output/'trace.jsonl'),'scene_manifest_sha256':result['scene_manifest_sha256'],
        'frames':len(records),'offered_recipient_messages':len(identities),'duration_s':records[-1]['time_s'],
        'positions':'recorded radio snapshots' if all('radio_positions' in f for f in frames) else 'recorded vehicle positions; drone held at recorded initial position; fixed virtual RSU/signal antennas',
        'scope':'Exogenous traffic including recorded ACKs; no commands executed, no new ACKs generated. Not a traffic-control benefit experiment.'}
    dump(output/'manifest.json',metadata)
    return metadata


def load_trace(directory):
    meta=json.loads((directory/'manifest.json').read_text())
    if digest(directory/'trace.jsonl')!=meta['trace_sha256']:raise ValueError('Trace hash mismatch')
    rows=readlines(directory/'trace.jsonl');seen=set();retired=set();previous=set()
    for i,row in enumerate(rows,1):
        if abs(row['time_s']-i*.05)>1e-6:raise ValueError('Invalid trace time')
        names=set(row['positions'])
        if not 2<=len(names)<=64 or names&retired:raise ValueError('Invalid active node set')
        retired.update(previous-names);previous=names
        for point in row['positions'].values():
            if len(point)!=3 or any(not math.isfinite(v) for v in point):raise ValueError('Invalid coordinates')
        for msg in row['messages']:
            if msg['id'] in seen:raise ValueError('Duplicate message')
            seen.add(msg['id'])
            if msg['source'] not in names or msg['destination'] not in names or msg['source']==msg['destination']:raise ValueError('Invalid endpoints')
            if not 1<=msg['length_bytes']<=65536 or not 0<msg['expires_s']-row['time_s']<=30+1e-6:raise ValueError('Invalid bytes/TTL')
    if len(rows)!=meta['frames'] or len(seen)!=meta['offered_recipient_messages']:raise ValueError('Manifest counts differ')
    return meta,rows


def describe(values):
    if not values:return {'n':0,'mean':None,'p95':None,'max':None}
    ordered=sorted(values)
    return {'n':len(values),'mean':sum(values)/len(values),'p95':ordered[math.ceil(.95*len(values))-1],'max':ordered[-1]}


def replay_case(trace, output, scene, backend, seed, samples=1000, channel_mode='online'):
    meta,rows=load_trace(trace)
    if channel_mode=='online' and digest(scene.with_name('ccsp_manifest.json'))!=meta['scene_manifest_sha256']:
        raise ValueError('Radio scene differs from recorded source')
    output.mkdir(parents=True,exist_ok=False)
    worker=None;pending={};results={};offered={};events=[];submitted=hashlib.sha256();wall=time.monotonic();network_metrics=None
    end=rows[-1]['time_s'];positions=rows[0]['positions']
    def consume(items, available_s):
        for item in items:
            identity=item['message_id']
            if identity not in pending or identity in results:raise ValueError('Unmatched/duplicate network result')
            msg,send=pending.pop(identity);arrival=item['sim_time_s']
            if arrival<send-1e-6:raise ValueError('Delivery precedes submission')
            delivered=item['status']=='delivered' and available_s<=msg['expires_s']+1e-6
            timely=delivered and available_s<=msg['command_deadline_s']+1e-6 and available_s<=end+1e-6
            event={'id':identity,'kind':msg['kind'],'status':('delivered' if delivered else 'expired') if item['status']=='delivered' else item['status'],
                'network_status':item['status'],'network_time_s':arrival,'available_s':available_s,'send_s':send,
                'latency_s':available_s-send,'age_s':available_s-msg['sample_s'],
                'timely_command_opportunity':msg['kind'] in COMMANDS and timely,'within_trace_window':available_s<=end+1e-6}
            results[identity]=event;events.append(event)
    try:
        if backend!='application':
            nodes=[{'name':n,'role':'vehicle' if n.startswith('vehicle_') else 'drone' if n=='drone_1' else 'rsu','position':p} for n,p in sorted(positions.items())]
            worker=Worker(Path(__file__).resolve().parents[2],nodes,output/'worker.log',channel_mode=channel_mode,
                scene_path=str(scene.resolve()) if scene else None,seed=seed,samples=samples,tx_power_w=0 if backend=='outage' else None,dynamic=True)
        for row in rows:
            now=row['time_s'];positions=row['positions']
            if worker:
                state=worker.request(op='advance',time_s=now,positions=positions);consume(state['results'],now);network_metrics=state['metrics']
            for msg in row['messages']:
                identity=msg['id'];pending[identity]=(msg,now);offered[identity]=msg
                submitted.update(json.dumps({'time_s':now,'message':msg},sort_keys=True,allow_nan=False).encode()+b'\n')
                if worker:worker.request(op='submit',message_id=identity,source=msg['source'],destination=msg['destination'],length_bytes=msg['length_bytes'],ttl_s=msg['expires_s']-now)
                else:consume([{'message_id':identity,'status':'delivered','sim_time_s':now}],now)
        # Drain queued traffic with final positions held. No new offers; tail is reported separately.
        now=end;deadline=max((m['expires_s'] for m in offered.values()),default=end)+.05
        while pending and now<deadline:
            now=round(now+.05,6)
            state=worker.request(op='advance',time_s=now,positions=positions);consume(state['results'],now);network_metrics=state['metrics']
        if pending:raise ValueError('Unresolved packets after TTL drain')
        delivered=[e for e in events if e['status']=='delivered']
        by_kind={}
        for kind in sorted({m['kind'] for m in offered.values()}):
            group=[e for e in events if e['kind']==kind];good=[e for e in group if e['status']=='delivered']
            by_kind[kind]={'offered':len(group),'delivered':len(good),'delivery_ratio':len(good)/len(group),'latency_s':describe([e['latency_s'] for e in good])}
        command_count=sum(m['kind'] in COMMANDS for m in offered.values())
        result={'backend':backend,'seed':seed,'samples':samples,'channel_mode':channel_mode,
            'trace_sha256':meta['trace_sha256'],'submitted_sha256':submitted.hexdigest(),'source':meta['source'],
            'offered':len(offered),'delivered':len(delivered),'delivery_ratio':len(delivered)/len(offered) if offered else None,
            'terminal_counts':{s:sum(e['status']==s for e in events) for s in sorted({e['status'] for e in events})},
            'latency_s':describe([e['latency_s'] for e in delivered]),'age_s':describe([e['age_s'] for e in delivered]),
            'command_offered':command_count,'timely_command_opportunities':sum(e['timely_command_opportunity'] for e in events),
            'tail_deliveries':sum(not e['within_trace_window'] for e in delivered),'trace_s':end,'drain_end_s':now,
            'wall_s':time.monotonic()-wall,'by_kind':by_kind,'network_metrics':network_metrics,
            'scope':'Ideal zero-delay application baseline; RF exposed on 50ms observation ticks. Recorded ACK traffic is exogenous, not proof of execution. Fixed final positions during drain.'}
        if backend=='outage' and delivered:raise ValueError('Outage delivered packets')
        (output/'events.jsonl').write_text(''.join(json.dumps(e,sort_keys=True)+'\n' for e in events))
        dump(output/'result.json',result)
        return result
    except BaseException as exc:
        dump(output/'failure.json',{'error':repr(exc)});raise
    finally:
        if worker:worker.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='op',required=True)
    p=sub.add_parser('export');p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p=sub.add_parser('run');p.add_argument('--trace',type=Path,required=True);p.add_argument('--scene',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seeds',type=int,nargs='+',default=[353]);p.add_argument('--samples',type=int,default=1000)
    args=parser.parse_args()
    if args.op=='export':print(json.dumps(export_trace(args.source,args.output),ensure_ascii=False,indent=2));return
    if len(set(args.seeds))!=len(args.seeds):parser.error('Duplicate seeds')
    args.output.mkdir(parents=True,exist_ok=False);all_results=[]
    dump(args.output/'request.json',{'trace':str(args.trace.resolve()),'scene':str(args.scene.resolve()),'seeds':args.seeds,'samples':args.samples,'source_sha256':{n:digest(Path(__file__).with_name(n)) for n in ['replay.py','bridge.py']}})
    for seed in args.seeds:
        for backend in ['application','uavnetsim','outage']:
            r=replay_case(args.trace,args.output/f'seed{seed}-{backend}',args.scene,backend,seed,args.samples);all_results.append(r)
            dump(args.output/'summary.json',{'cases':all_results,'identical_submissions':len({r['submitted_sha256'] for r in all_results})==1})
            print(json.dumps({k:r[k] for k in ['backend','seed','offered','delivered','delivery_ratio','wall_s']}),flush=True)


if __name__=='__main__':main()
