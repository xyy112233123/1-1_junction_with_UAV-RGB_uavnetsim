"""Make the independent log auditor reject plausible corrupt records."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from audit_direct import audit

class AuditDirectTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.case=Path(self.temp.name)
        self.msg=dict(message_id='v1',source='vehicle_1',destination='drone_1',type='vehicle.state',
                      send_sim_time_s=100,sample_sim_time_s=100,ttl_s=1,payload={'actor_id':1})
        ack=dict(message_id='a1',source='drone_1',destination='vehicle_1',type='vehicle.state.ack',send_sim_time_s=100.1,
                 payload={'ack_for':'v1'})
        self.events=[{'event':'sent','message':self.msg},{'event':'app_vehicle_state_received','message_id':'v1','source':'vehicle_1','destination':'drone_1','sim_time_s':100.1,'payload':{'actor_id':1}},
                     {'event':'sent','message':ack},{'event':'app_vehicle_state_ack_received','message_id':'a1','ack_for':'v1','destination':'vehicle_1','sim_time_s':100.2,'drone_receive_sim_time_s':100.1,'round_trip_latency_s':.2},
                     {'event':'app_direct_snapshot','sim_time_s':100.2,'active_vehicles':['vehicle_1'],'latest':{'vehicle_1':{'message_id':'v1'}},'pending_acks':0,'network_pending':0,'queue_sizes':{}}]
        frames=[{'world_s':t,'elapsed_s':t-100,'radio_positions':{'vehicle_1':[0,0,0],'drone_1':[0,0,10]}} for t in (100,100.1,100.2,102)]
        (self.case/'frames.jsonl').write_text(''.join(json.dumps(f)+'\n' for f in frames))
        result={'status':'passed','errors':[],'communication':{'direct_state_sent':1,'direct_state_received':1,'direct_ack_received':1},'cars':1,'simulated_s':2,'compute_wall_s':2,'traffic':{'events':[],'spawned':1,'max_active':1}}
        (self.case/'result.json').write_text(json.dumps(result))
    def check(self):
        (self.case/'communication.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in self.events));return audit(self.case)
    def test_valid_causal_chain(self):self.assertTrue(self.check()['passed'])
    def test_local_cancellation_before_broker_admission(self):
        self.events=[{'event':'app_message_queued','message':self.msg},
                     {'event':'app_direct_snapshot','sim_time_s':100.2,'active_vehicles':['vehicle_1'],
                      'latest':{},'pending_acks':1,'network_pending':0,'queue_sizes':{}},
                     {'event':'app_vehicle_state_departed','message_id':'v1','source':'vehicle_1','sim_time_s':100.25},
                     {'event':'app_vehicle_left','source':'vehicle_1','sim_time_s':100.25}]
        path=self.case/'result.json';data=json.loads(path.read_text())
        data['communication'].update(direct_state_received=0,direct_ack_received=0);path.write_text(json.dumps(data))
        result=self.check();self.assertTrue(result['passed'],result['errors'])
        self.assertEqual(result['vehicles'][0]['cancelled_before_broker'],1)
        self.assertEqual(result['broker_admitted'],0)

    def test_cross_vehicle_ack(self):
        self.events[3]['destination']='vehicle_2'
        self.assertTrue(any('ack_cross_vehicle' in e for e in self.check()['errors']))
    def test_cross_vehicle_state(self):
        self.events[1]['payload']['actor_id']=2
        self.assertTrue(any('receive_identity_or_payload_mismatch' in e for e in self.check()['errors']))
    def test_expired_cache(self):
        self.events[-1]['sim_time_s']=102
        self.assertTrue(any('snapshot_expired_latest' in e for e in self.check()['errors']))
    def test_duplicate_application_receive(self):
        self.events.insert(2,copy.deepcopy(self.events[1]))
        self.assertTrue(any('duplicate_application_receive' in e for e in self.check()['errors']))

if __name__=='__main__':unittest.main()
