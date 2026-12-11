import importlib.util
import json
from pathlib import Path
import sys

import pytest

DIRECTORY=Path(__file__).resolve().parents[1]/'integrations/ccsp'
sys.path.insert(0,str(DIRECTORY))
import replay
from fixed_demand import fixed_flow_class


def trace(tmp_path, deadline=.09):
    folder=tmp_path/'trace';folder.mkdir()
    positions={'car':[10,10,1.5],'drone':[10,10,30]}
    msg={'id':'one','source':'car','destination':'drone','kind':'vehicle.advice','length_bytes':100,
         'sample_s':.05,'expires_s':.09,'command_deadline_s':deadline}
    rows=[{'time_s':.05,'positions':positions,'messages':[msg]}, {'time_s':.1,'positions':positions,'messages':[]}]
    (folder/'trace.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    replay.dump(folder/'manifest.json',{'trace_sha256':replay.digest(folder/'trace.jsonl'),'frames':2,
        'offered_recipient_messages':1,'source':'test'})
    return folder


class FakeWorker:
    def __init__(self,*args,**kwargs):self.queued=[];self.outage=kwargs.get('tx_power_w')==0
    def request(self,op,**kwargs):
        if op=='submit':self.queued.append(kwargs);return {'packet_id':1}
        output=[]
        for m in self.queued:
            output.append({'message_id':m['message_id'],'status':'expired' if self.outage else 'delivered','sim_time_s':.08})
        self.queued=[]
        return {'results':output,'metrics':{}}
    def close(self):pass


def test_identical_inputs_and_observation_tick_ttl(tmp_path,monkeypatch):
    folder=trace(tmp_path);monkeypatch.setattr(replay,'Worker',FakeWorker)
    a=replay.replay_case(folder,tmp_path/'a',None,'application',353,channel_mode='a2a')
    b=replay.replay_case(folder,tmp_path/'b',None,'uavnetsim',353,channel_mode='a2a')
    c=replay.replay_case(folder,tmp_path/'c',None,'outage',353,channel_mode='a2a')
    assert a['submitted_sha256']==b['submitted_sha256']==c['submitted_sha256']
    assert a['delivered']==1 and a['timely_command_opportunities']==1
    # RF succeeds at .08 but application sees it at .10, beyond .09 TTL.
    assert b['terminal_counts']=={'expired':1}
    assert b['delivered']==c['delivered']==0


def test_expired_command_is_not_execution_opportunity(tmp_path):
    folder=trace(tmp_path,deadline=.04)
    r=replay.replay_case(folder,tmp_path/'a',None,'application',353,channel_mode='a2a')
    assert r['delivered']==1 and r['timely_command_opportunities']==0


def test_replay_rejects_changed_trace(tmp_path):
    folder=trace(tmp_path)
    with (folder/'trace.jsonl').open('a') as f:f.write('\n')
    with pytest.raises(ValueError,match='hash mismatch'):replay.load_trace(folder)


class BaseFlow:
    def __init__(self,blocked=False):
        self.target=1;self.routes=[{'in_road':3}];self.spawn_every_s=1
        self.stats={'events':[]};self.vehicles={};self.config={'center':[0,0]};self.blocked=blocked
    def _lane_available(self,r):return not self.blocked
    def _spawn(self,*args):raise AssertionError('Must not spawn a replacement or late actor')


def test_fixed_demand_aborts_blocked_route():
    flow=fixed_flow_class(BaseFlow)(blocked=True)
    with pytest.raises(RuntimeError,match='insertion occupied'):flow.update(0)
    assert flow.next_spawn==0


def test_fixed_demand_aborts_missed_schedule():
    flow=fixed_flow_class(BaseFlow)()
    with pytest.raises(RuntimeError,match='Missed planned'):flow.update(.05)


def test_fixed_demand_never_replenishes_completed_cohort():
    flow=fixed_flow_class(BaseFlow)();flow.next_spawn=1
    assert flow.update(10)==[]


def test_control_evaluation_keeps_censored_vehicles(tmp_path,monkeypatch):
    import evaluate_control
    monkeypatch.setattr(evaluate_control,'audit',lambda d:{'paired_comparison_ready':True})
    for backend in ['passive','application','uavnetsim','outage']:
        folder=tmp_path/backend;folder.mkdir()
        r={'backend':backend,'cars':2,'seed':1,'fixed_demand':True,'simulated_s':60,
            'traffic':{'demand_sha256':'same','completed_trips':[{'actor_id':1,'travel_s':10}],
                'events':[{'type':'spawn','actor_id':1,'spawn_sim_time_s':0},
                          {'type':'spawn','actor_id':2,'spawn_sim_time_s':1}]},
            'stopped_vehicle_s':30,'communication':{'vehicle_speed_applied':0,'signal_timing_applied':0},'compute_wall_s':1}
        replay.dump(folder/'result.json',r)
    result=evaluate_control.evaluate(tmp_path)
    for arm in result['paired'][0]['arms'].values():
        assert arm['completed']==1 and arm['censored']==1
        assert arm['restricted_mean_time_in_system_s']==34.5
        assert arm['stopped_s_reduction_vs_passive']==0


def test_control_evaluation_rejects_unmatched_demand(tmp_path,monkeypatch):
    import evaluate_control
    monkeypatch.setattr(evaluate_control,'audit',lambda d:{'paired_comparison_ready':False})
    with pytest.raises(ValueError,match='matched spawn records failed'):
        evaluate_control.evaluate(tmp_path)


def test_visual_replay_distinguishes_app_receive_and_ack(tmp_path):
    import visualize_direct
    case=tmp_path/'case';case.mkdir()
    frames=[{'elapsed_s':.05,'world_s':10.05,'radio_positions':{'vehicle_1':[1,2,0],
             'drone_1':[4,5,10]}},
            {'elapsed_s':.1,'world_s':10.1,'radio_positions':{'vehicle_1':[1,2,0],
             'drone_1':[4,5,10]}}]
    (case/'frames.jsonl').write_text(''.join(json.dumps(f)+'\n' for f in frames))
    msg={'message_id':'vehicle_1:2','type':'vehicle.state','source':'vehicle_1',
         'destination':'drone_1','send_sim_time_s':10.05,'ttl_s':1,
         'payload':{'actor_id':1,'speed_m_s':3}}
    ack={'message_id':'drone_1:1','type':'vehicle.state.ack','source':'drone_1',
         'destination':'vehicle_1','send_sim_time_s':10.08,
         'payload':{'ack_for':'vehicle_1:2'}}
    events=[{'event':'sent','message':msg},
            {'event':'network_result','message_id':'vehicle_1:2->drone_1',
             'status':'delivered','ccsp_sim_time_s':10.07},
            {'event':'app_vehicle_state_received','message_id':'vehicle_1:2',
             'sim_time_s':10.08},
            {'event':'sent','message':ack},
            {'event':'app_vehicle_state_ack_received','message_id':'drone_1:1',
             'ack_for':'vehicle_1:2','sim_time_s':10.1}]
    (case/'communication.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
    data=visualize_direct.prepare(case)
    state=data['states'][0]
    assert state['status']=='ACK 已收到'
    assert state['one_way_ms']==30.0 and state['round_trip_ms']==50.0
    assert state['network']=='delivered'
