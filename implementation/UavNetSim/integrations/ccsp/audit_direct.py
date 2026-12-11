#!/usr/bin/env python3
"""Audit vehicle identity, freshness, ACK causality and backlog from business logs."""
import argparse
import bisect
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path


def latency(values):
    values=sorted(values)
    return {'n':len(values),'mean_ms':round(sum(values)/len(values)*1000,3) if values else None,
            'p95_ms':round(values[math.ceil(.95*len(values))-1]*1000,3) if values else None,
            'max_ms':round(max(values)*1000,3) if values else None}


def audit(case):
    result=json.loads((case/'result.json').read_text())
    frames=[json.loads(s) for s in (case/'frames.jsonl').read_text().splitlines()]
    events=[json.loads(s) for s in (case/'communication.jsonl').read_text().splitlines()]
    # The broker records sent envelopes on the next nonblocking pump; use their
    # original send time when auditing application snapshots emitted earlier.
    all_states={e['message']['message_id']:e['message'] for e in events if e['event'] in ('sent','app_message_queued')
                and e['message']['type']=='vehicle.state' and e['message']['destination']=='drone_1'}
    legacy_cancel={e['message_id']:e for e in events if e['event']=='app_vehicle_state_departed' and e['message_id'] not in all_states}
    has_queue_log=any(e['event']=='app_message_queued' for e in events)
    legacy_snapshots=[];broker_states=set()
    times=[f['world_s'] for f in frames]; origin=times[0]-frames[0]['elapsed_s']; end=times[-1]
    sends={}; states={}; received={}; acked={}; ack_sent={}; outcomes={}; latest={}; closed_pending=set(); ack_outcomes={}
    rows={}; errors=[]; rejected=Counter(); snapshots=[]; phases=[]
    def fail(reason,identity):errors.append(f'{reason}: {identity}')
    def frame_at(now):return frames[max(0,bisect.bisect_right(times,now+.001)-1)]
    def row(name):
        if name not in rows:
            rows[name]={'vehicle':name,'sent':0,'received':0,'ack':0,'expired':0,'dropped':0,
                        'departed':0,'pending_at_end':0,'ack_timeout':0,'receive_rejections':0,
                        'wrong_ack_rejections':0,'ack_expired':0,'ack_dropped':0,'cancelled_on_departure':0,'cancelled_before_broker':0,'one_way':[],'rtt':[],'distances':[],
                        'outage_sent':0,'outage_received':0,'recovery_sent':0,'recovery_received':0}
        return rows[name]
    for event in events:
        kind=event['event']; identity=event.get('message_id'); now=event.get('sim_time_s')
        if kind in ('sent','app_message_queued'):
            msg=event['message']; identity=msg['message_id']
            if kind=='sent' and msg['type']=='vehicle.state' and msg['destination']=='drone_1':broker_states.add(identity)
            if identity in sends:
                if kind=='sent' and has_queue_log:
                    if msg!=sends[identity]:fail('queued_broker_payload_mismatch',identity)
                    continue
                fail('duplicate_sent_id',identity)
            sends[identity]=msg
            if msg['type']=='vehicle.state' and msg['destination']=='drone_1':
                states[identity]=msg; r=row(msg['source']); r['sent']+=1
                if msg['source']!='vehicle_'+str(msg['payload'].get('actor_id')):fail('send_actor_mismatch',identity)
                points=frame_at(msg['send_sim_time_s'])['radio_positions']
                if msg['source'] not in points:fail('send_from_absent_vehicle',identity)
                else:r['distances'].append(math.dist(points[msg['source']],points['drone_1']))
            elif msg['type']=='vehicle.state.ack':
                ref=msg['payload'].get('ack_for'); original=states.get(ref)
                if original is None or ref not in received:fail('ack_without_receive',identity)
                elif msg['source']!='drone_1' or msg['destination']!=original['source']:fail('ack_wrong_vehicle',identity)
                if ref in ack_sent:fail('duplicate_ack_send',identity)
                ack_sent[ref]=msg
        elif kind=='network_result':
            ref,_,dest=identity.partition('->')
            if ref in states and dest=='drone_1':outcomes[ref]=event
            elif ref in sends and sends[ref]['type']=='vehicle.state.ack':ack_outcomes[ref]=event
        elif kind=='app_vehicle_state_received':
            msg=states.get(identity)
            if msg is None:fail('receive_without_send',identity);continue
            name=msg['source'];r=row(name)
            if identity in received:fail('duplicate_application_receive',identity)
            if event['source']!=name or event['destination']!='drone_1' or event['payload']!=msg['payload']:fail('receive_identity_or_payload_mismatch',identity)
            if now-msg['sample_sim_time_s']>msg['ttl_s']+1e-6 or now<msg['send_sim_time_s']-1e-6:fail('expired_or_future_receive',identity)
            if name in latest and msg['sample_sim_time_s']<=latest[name]['sample_sim_time_s']:fail('latest_state_regressed',identity)
            if name not in frame_at(now)['radio_positions']:fail('departed_vehicle_accepted',identity)
            latest[name]=msg;received[identity]=event;r['received']+=1;r['one_way'].append(now-msg['send_sim_time_s'])
        elif kind=='app_vehicle_state_ack_received':
            ref=event['ack_for'];msg=states.get(ref);ack=sends.get(identity)
            if msg is None or ref not in received or ack is None:fail('ack_missing_causal_chain',identity);continue
            if ref in acked:fail('duplicate_ack_applied',identity)
            if event['destination']!=msg['source'] or ack['destination']!=msg['source'] or ack['payload'].get('ack_for')!=ref:fail('ack_cross_vehicle',identity)
            if abs(event['drone_receive_sim_time_s']-received[ref]['sim_time_s'])>1e-6:fail('ack_wrong_receive_time',identity)
            if abs(event['round_trip_latency_s']-(now-msg['send_sim_time_s']))>1e-6:fail('ack_wrong_latency',identity)
            acked[ref]=event;row(msg['source'])['ack']+=1;row(msg['source'])['rtt'].append(now-msg['send_sim_time_s'])
        elif kind=='app_vehicle_state_departed':
            closed_pending.add(identity);row(event['source'])['cancelled_on_departure']+=1
        elif kind=='app_vehicle_left':latest.pop(event['source'],None)
        elif kind=='app_direct_snapshot':
            snapshots.append(event)
            expected_pending={identity for identity,m in all_states.items() if m['send_sim_time_s']<=now+1e-6}-set(acked)-closed_pending
            if event['pending_acks']!=len(expected_pending):
                # Old logs omit producer envelopes cancelled on the very next tick.
                # Account only explicit departure IDs in that 50 ms boundary; never infer a payload.
                boundary=[identity for identity,e in legacy_cancel.items() if 0<=e['sim_time_s']-now<=.05001 and e['source'] in event['active_vehicles']]
                if not has_queue_log and event['pending_acks']==len(expected_pending)+len(boundary):
                    legacy_snapshots.append({'sim_time_s':now,'unlogged_cancelled_ids':boundary})
                else:fail('snapshot_pending_mismatch',f"{now}: {event['pending_acks']} != {len(expected_pending)}")
            for name,item in event['latest'].items():
                ref=item['message_id'];msg=states.get(ref)
                if msg is None or ref not in received or msg['source']!=name:fail('snapshot_wrong_vehicle',ref);continue
                if name not in event['active_vehicles']:fail('snapshot_departed_vehicle',ref)
                if now-msg['sample_sim_time_s']>msg['ttl_s']+1e-6:fail('snapshot_expired_latest',ref)
                if latest.get(name,{}).get('message_id')!=ref:fail('snapshot_not_latest_sample',ref)
        elif kind=='node_receive_rejected':
            rejected[event['reason']]+=1
            name=event['source'] if event['source'].startswith('vehicle_') else event['node']
            original=sends.get(identity,{})
            if name.startswith('vehicle_') and (original.get('type')=='vehicle.state.ack' or original.get('destination')=='drone_1' and original.get('type')=='vehicle.state'):
                row(name)['receive_rejections']+=1
        elif kind=='app_vehicle_ack_rejected':
            rejected[event['reason']]+=1;row(event['destination'])['wrong_ack_rejections']+=1
        elif kind=='app_vehicle_state_rejected':rejected[event['reason']]+=1;row(event['source'])['receive_rejections']+=1
        elif kind=='app_vehicle_state_missing_ack':
            row(event['source'])['ack_timeout']+=1;closed_pending.add(identity)
        elif kind=='scenario_radio_power':phases.append(event)
    for identity,event in legacy_cancel.items():
        if has_queue_log:fail('departure_without_queued_envelope',identity)
        if not identity.startswith(event['source']+':'):fail('legacy_cancel_wrong_identity',identity)
        if not any(e['event']=='app_vehicle_left' and e['source']==event['source'] and abs(e['sim_time_s']-event['sim_time_s'])<1e-6 for e in events):fail('legacy_cancel_without_vehicle_exit',identity)
        if any(e.get('message_id','').split('->')[0]==identity and e['event'] in ('network_submitted','network_result','app_vehicle_state_received','delivered') for e in events):fail('legacy_cancel_was_transmitted',identity)
        row(event['source'])['sent']+=1;row(event['source'])['cancelled_before_broker']+=1
    outage=result.get('scenario',{}).get('outage')
    for identity,msg in states.items():
        r=row(msg['source']);outcome=outcomes.get(identity);
        if identity not in broker_states and identity in closed_pending:r['cancelled_before_broker']+=1
        t=msg['send_sim_time_s']-origin
        if outcome and outcome['status']!='delivered':
            key='departed' if outcome.get('reason')=='node_departed' else outcome['status']
            r[key]+=1
        if identity not in acked and identity not in closed_pending and not (outcome and outcome['status']!='delivered') and end-msg['send_sim_time_s']<=3:r['pending_at_end']+=1
        if outage and outage[0]+.1<=t<outage[1]-msg['ttl_s']:
            r['outage_sent']+=1;r['outage_received']+=int(identity in received)
        if outage and t>=outage[1]+2:
            r['recovery_sent']+=1;r['recovery_received']+=int(identity in received)
    for identity,outcome in ack_outcomes.items():
        if outcome['status'] in ('expired','dropped'):
            row(sends[identity]['destination'])['ack_'+outcome['status']]+=1
    for r in rows.values():
        r['delivery_pct']=round(100*r['received']/r['sent'],3) if r['sent'] else None
        r['ack_pct']=round(100*r['ack']/r['sent'],3) if r['sent'] else None
        r['one_way']=latency(r['one_way']);r['rtt']=latency(r['rtt'])
        ds=r.pop('distances');r['distance_min_m']=round(min(ds),2) if ds else None;r['distance_max_m']=round(max(ds),2) if ds else None
    net=result['communication']
    for key,value in [('direct_state_sent',len(states)+len(legacy_cancel)),('direct_state_received',len(received)),('direct_ack_received',len(acked))]:
        if net.get(key)!=value:fail('result_counter_mismatch',key)
    if result['status']!='passed':fail('run_failed',result['errors'])
    if not snapshots:fail('missing_diagnostics',str(case))
    pending_peak=max((s['pending_acks'] for s in snapshots),default=0)
    if pending_peak>16*result['cars']:fail('ack_backlog_exceeds_3_second_bound',pending_peak)
    recovery_snapshots=[s for s in snapshots if outage and s['sim_time_s']-origin>=outage[1]+2]
    recovery_drained=any(sum(s['queue_sizes'].values())==0 and s['pending_acks']<=2*result['cars'] for s in recovery_snapshots) if outage else None
    if outage:
        if not recovery_drained:fail('backlog_not_drained_after_recovery','no recovered queue/pending snapshot')
        if [e['outage'] for e in phases]!=[True,False]:fail('outage_recovery_not_applied',phases)
        if sum(r['outage_received'] for r in rows.values()):fail('delivery_during_full_RF_outage','unexpected')
        if not sum(r['recovery_received'] for r in rows.values()):fail('no_delivery_after_recovery','unexpected')
    concurrent=Counter(round(msg['send_sim_time_s'],3) for msg in states.values())
    traffic=result['traffic']
    spawn_ids=[e['actor_id'] for e in traffic['events'] if e['type']=='spawn']
    if len(spawn_ids)!=len(set(spawn_ids)):fail('respawn_reused_actor_id',spawn_ids)
    departures=[e for e in traffic['events'] if e['type']=='despawn']
    return {'case':str(case),'passed':not errors,'errors':errors,'cars':result['cars'],
            'seconds':result['simulated_s'],'wall_seconds':result['compute_wall_s'],
            'sent':len(states)+len(legacy_cancel),'broker_admitted':len(broker_states),
            'producer_queue_logging':has_queue_log,'legacy_missing_envelopes':list(legacy_cancel),'legacy_boundary_snapshots':legacy_snapshots,'received':len(received),'ack':len(acked),'vehicles':sorted(rows.values(),key=lambda r:r['vehicle']),
            'rejected':dict(rejected),'snapshot_count':len(snapshots),'peak_pending_acks':pending_peak,
            'peak_network_pending':max((s['network_pending'] for s in snapshots),default=0),
            'peak_queue_total':max((sum(s['queue_sizes'].values()) for s in snapshots),default=0),
            'final_queue_total':sum(snapshots[-1]['queue_sizes'].values()) if snapshots else None,
            'spawned':traffic['spawned'],'departed':len(departures),
            'scheduled_departures':sum(e.get('reason')=='scheduled_recycle' for e in departures),
            'peak_simultaneous_reports':max(concurrent.values(),default=0),'peak_active':traffic['max_active'],
            'outage':outage,'radio_power_events':phases,'backlog_drained_after_recovery':recovery_drained,
            'pending_at_end':sum(r['pending_at_end'] for r in rows.values()),
            'application_pending_at_end':len(set(states)-set(acked)-closed_pending),
            'recovery_sent':sum(r['recovery_sent'] for r in rows.values()),
            'recovery_received':sum(r['recovery_received'] for r in rows.values()),
            'outage_sent':sum(r['outage_sent'] for r in rows.values()),
            'outage_received':sum(r['outage_received'] for r in rows.values())}


def write_report(root):
    cases=sorted(p.parent for p in root.rglob('result.json') if (p.parent/'communication.jsonl').exists())
    reports=[audit(case) for case in cases]
    data={'passed':bool(reports) and all(r['passed'] for r in reports),'cases':reports,
          'scope':'Finite recorded cases. PDR uses all sent states; pending at recording end remains censored. RF outage covers all nodes.'}
    (root/'DIRECT_AUDIT.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    fields=['case','vehicle','sent','received','delivery_pct','ack','ack_pct','expired','dropped','departed','pending_at_end','ack_timeout','receive_rejections','wrong_ack_rejections','ack_expired','ack_dropped','cancelled_on_departure','cancelled_before_broker','distance_min_m','distance_max_m','one_way_mean_ms','one_way_p95_ms','rtt_mean_ms','rtt_p95_ms','outage_sent','outage_received','recovery_sent','recovery_received']
    with (root/'PER_VEHICLE.csv').open('w',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=fields);writer.writeheader()
        for case in reports:
            for r in case['vehicles']:
                flat={**r,'case':str(Path(case['case']).relative_to(root))}
                for key in ('one_way','rtt'):
                    flat[key+'_mean_ms']=r[key]['mean_ms'];flat[key+'_p95_ms']=r[key]['p95_ms']
                writer.writerow({key:flat.get(key) for key in fields})
    lines=['# 多车直传稳定性审计','','业务日志审计：'+('通过' if data['passed'] else '失败'),'',
           '| 案例 | 秒 | 发送 | 机收 | ACK | 同时上报峰值 | 生成/退出 | 待确认峰值 | 结果 |',
           '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |']
    for r in reports:
        lines.append(f"| {Path(r['case']).relative_to(root)} | {r['seconds']:g} | {r['sent']} | {r['received']} | {r['ack']} | {r['peak_simultaneous_reports']} | {r['spawned']}/{r['departed']} | {r['peak_pending_acks']} | {'通过' if r['passed'] else '失败'} |")
    lines+=['','逐车数据见 [PER_VEHICLE.csv](PER_VEHICLE.csv)，原始审计及异常明细见 [DIRECT_AUDIT.json](DIRECT_AUDIT.json)。',
            '送达率 = 无人机业务收到 / 车辆直发状态数；ACK 率使用同一分母。结束时待确认不算成功，也不提前判失败。单向/往返延迟仅统计相应已完成的消息。',
            '退出车辆使用新 actor ID 重新生成；scheduled_recycle 是主动施加的生命周期事件。零功率断网会影响全体无线节点，恢复后继续使用原会话。',
            '无线失败和应用 ACK 超时可能对应同一条消息，不能相加当作不同丢包；应用层待确认会在 3 秒或车辆退出时清理。',
            '审计逐条核对消息载荷、源车辆、接收时间、ACK 引用与车辆、重复应用、最新状态样本顺序、有效期、退出清理，以及最终统计。']
    for r in reports:
        lines+=['',f"## {Path(r['case']).relative_to(root)}",'',f"拒收统计：{r['rejected']}；无线待处理峰值 {r['peak_network_pending']}；发送队列峰值/末值 {r['peak_queue_total']}/{r['final_queue_total']}；记录结束页面待确认 {r['pending_at_end']}，应用层尚待清理/回执 {r['application_pending_at_end']}。断网完全窗口发送/收到 {r['outage_sent']}/{r['outage_received']}，恢复 2 秒后发送/收到 {r['recovery_sent']}/{r['recovery_received']}；恢复后积压消退检查：{r['backlog_drained_after_recovery']}。"]
        lines+=['','| 车辆 | 发送/收到/ACK | 送达率 | 单向均值/P95 ms | RTT均值/P95 ms | 过期/退出失败 |', '| --- | ---: | ---: | ---: | ---: | ---: |']
        for v in r['vehicles']:
            lines.append(f"| {v['vehicle']} | {v['sent']}/{v['received']}/{v['ack']} | {v['delivery_pct']}% | {v['one_way']['mean_ms']}/{v['one_way']['p95_ms']} | {v['rtt']['mean_ms']}/{v['rtt']['p95_ms']} | {v['expired']}/{v['departed']} |")
        if r['legacy_missing_envelopes']:lines+=['',f"旧日志缺少入队载荷的本地取消消息：{r['legacy_missing_envelopes']}。这些 ID 在下一帧车辆退出时有明确取消记录，未提交无线、未业务接收；计入应用发送分母，单列 cancelled_before_broker，不推造载荷或延迟。应用入队日志已在后续版本补齐。"]
        if r['errors']:lines+=['',*r['errors']]
    (root/'STABILITY_REPORT.md').write_text('\n'.join(lines)+'\n')
    return data

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('root',type=Path);args=parser.parse_args()
    data=write_report(args.root);print(json.dumps({'passed':data['passed'],'cases':len(data['cases'])}))
    raise SystemExit(0 if data['passed'] else 1)
