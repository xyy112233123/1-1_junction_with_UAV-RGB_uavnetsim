"""Negative protocol tests against the installed CCSP code (real localhost TCP)."""
import copy
import io
import json
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path('/ssd/xyy/for_carla/custom_maps/ccsp/scripts')))
from j353_network import Bus, Node, DirectStateGuard


def state(source='vehicle_11', seq=1, sample=10):
    return dict(source=source,destination='drone_1',seq=seq,ttl_s=1,
                sample_sim_time_s=sample,send_sim_time_s=sample,
                message_id=f'{source}:{seq}',type='vehicle.state',payload={'actor_id':int(source[8:])})


class StabilityProtocolTests(unittest.TestCase):
    def test_per_vehicle_identity_and_sample_order(self):
        guard=DirectStateGuard(); active={'vehicle_11','vehicle_12'}
        first=state(); self.assertIsNone(guard.state_reason(first,active,10.1))
        wrong=state('vehicle_12'); wrong['payload']['actor_id']=11
        self.assertEqual(guard.state_reason(wrong,active,10.1),'actor_identity_mismatch')
        self.assertIsNone(guard.state_reason(state('vehicle_12'),active,10.1))
        for bad in (first,state(seq=3,sample=9.9)):
            self.assertEqual(guard.state_reason(bad,active,10.2),'duplicate_or_stale_sample')
        self.assertEqual(guard.latest['vehicle_11'],(10,1))
        self.assertIsNone(guard.state_reason(state(seq=4,sample=10.2),active,10.3))

    def test_expired_future_and_departed_state(self):
        guard=DirectStateGuard()
        for now in (9,11.1):
            self.assertEqual(guard.state_reason(state(),{'vehicle_11'},now),'expired_or_future')
        self.assertEqual(guard.state_reason(state(),set(),10.1),'inactive_or_wrong_destination')
        self.assertEqual(guard.latest,{})

    def test_wrong_ack_does_not_remove_other_vehicle_outstanding(self):
        pending={'vehicle_11:1':('vehicle_11',10),'vehicle_12:1':('vehicle_12',10)}
        msg=dict(source='drone_1',destination='vehicle_12',payload={
            'ack_for':'vehicle_11:1','status':'received','drone_receive_sim_time_s':10.1})
        expected=copy.deepcopy(pending)
        self.assertEqual(DirectStateGuard.ack_reason(msg,'vehicle_12',pending,10.2),'wrong_vehicle_ack')
        self.assertEqual(pending,expected)
        msg['destination']='vehicle_11'
        self.assertIsNone(DirectStateGuard.ack_reason(msg,'vehicle_11',pending,10.2))
        pending.pop(msg['payload']['ack_for'])
        self.assertEqual(DirectStateGuard.ack_reason(msg,'vehicle_11',pending,10.3),'unknown_or_duplicate_ack')

    def test_malformed_ack_does_not_mutate_pending(self):
        pending={'vehicle_11:1':('vehicle_11',10)}
        msg=dict(source='drone_1',destination='vehicle_11',payload={
            'ack_for':'vehicle_11:1','status':'received','drone_receive_sim_time_s':float('nan')})
        self.assertEqual(DirectStateGuard.ack_reason(msg,'vehicle_11',pending,10.2),'invalid_ack_time')
        self.assertIn('vehicle_11:1',pending)
        msg['payload'].update(status='wrong',drone_receive_sim_time_s=10.1)
        self.assertEqual(DirectStateGuard.ack_reason(msg,'vehicle_11',pending,10.2),'invalid_ack_status')

    def test_queued_envelope_survives_departure_before_broker_pump(self):
        log=io.StringIO();bus=Bus(0,log);car=Node(bus,'vehicle_11')
        try:
            identity=car.send('vehicle.state','drone_1',{'actor_id':11},10,ttl=1)
            car.close()
            rows=[json.loads(s) for s in log.getvalue().splitlines()]
            queued=[e['message'] for e in rows if e['event']=='app_message_queued']
            self.assertEqual(len(queued),1)
            self.assertEqual(queued[0]['message_id'],identity)
            self.assertEqual(queued[0]['payload']['actor_id'],11)
            self.assertFalse(any(e['event']=='sent' for e in rows))
        finally:bus.close()

    def test_tcp_duplicate_expiry_wrong_session_and_out_of_order(self):
        log=io.StringIO(); bus=Bus(0,log); car=Node(bus,'vehicle_11'); drone=Node(bus,'drone_1')
        try:
            for _ in range(4):
                car.receive(10);drone.receive(10);bus.pump(10)
            car.send('vehicle.state','drone_1',{'actor_id':11},10,ttl=1)
            received=[]
            for _ in range(4):
                car.receive(10.1);bus.pump(10.1);received+=drone.receive(10.1)
            self.assertEqual(len(received),1)
            valid=received[0];peer=bus.nodes['drone_1']
            # Inject at the receiving transport boundary, retaining real Node.receive filters.
            variants=[valid,{**valid,'seq':0}, {**valid,'seq':2,'sample_sim_time_s':8},
                      {**valid,'seq':3,'run_id':'other-run'}, {**valid,'seq':4,'destination':'vehicle_12'}]
            for msg in variants:peer.queue(msg)
            peer.pump()
            self.assertEqual(drone.receive(10.2),[])
            text=log.getvalue()
            for reason in ('duplicate_or_out_of_order','expired','wrong_session','wrong_destination'):
                self.assertIn(reason,text)
            fresh={**valid,'seq':5,'sample_sim_time_s':10.2,'message_id':'vehicle_11:5'}
            peer.queue(fresh);peer.pump()
            self.assertEqual(drone.receive(10.3),[fresh])
        finally:
            car.close();drone.close();bus.close()

if __name__=='__main__':unittest.main()
