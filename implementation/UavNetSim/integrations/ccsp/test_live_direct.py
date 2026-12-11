"""Contract checks for the live view's business-event accounting."""
import json
from pathlib import Path
import tempfile
import unittest

from live_direct import CaseReader


class LiveDirectTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.case = Path(self.temp.name)
        self.frames = self.case/'frames.jsonl'
        self.events = self.case/'communication.jsonl'

    def append(self, path, record):
        with path.open('a') as stream:
            stream.write(json.dumps(record)+'\n')

    def frame(self, elapsed):
        self.append(self.frames, {'step': round(elapsed/.05), 'elapsed_s': elapsed,
            'world_s': 100+elapsed, 'radio_positions': {
                'drone_1': [0, 0, 10], 'vehicle_1': [2, 3, 1]}})

    def send(self, id, at, kind='vehicle.state', source='vehicle_1', target='drone_1', payload=None):
        self.append(self.events, {'event': 'sent', 'message': {
            'message_id': id, 'type': kind, 'source': source,
            'destination': target, 'send_sim_time_s': at,
            'ttl_s': 1, 'payload': payload or {'speed_m_s': 2}}})

    def test_incremental_ack_and_latest_received(self):
        reader = CaseReader(self.case)
        self.assertTrue(reader.snapshot()['waiting'])
        self.frame(.05)
        self.send('vehicle_1:1', 100.05)
        first = reader.snapshot()
        self.assertEqual(first['metrics']['sent'], 1)
        self.assertEqual(first['metrics']['pending'], 1)
        self.append(self.events, {'event': 'app_vehicle_state_received',
            'message_id': 'vehicle_1:1', 'sim_time_s': 100.15})
        self.send('drone_1:1', 100.15, 'vehicle.state.ack', 'drone_1', 'vehicle_1',
                  {'ack_for': 'vehicle_1:1'})
        self.frame(.15)
        received = reader.snapshot()
        self.assertEqual(received['metrics']['drone_received'], 1)
        self.assertEqual(received['recent'][0]['status'], 'ack_returning')
        self.assertEqual(received['metrics']['ack_received'], 0)
        self.assertEqual(received['latest_received']['vehicle_1']['payload']['speed_m_s'], 2)
        self.append(self.events, {'event': 'app_vehicle_state_ack_received',
            'ack_for': 'vehicle_1:1', 'sim_time_s': 100.25})
        self.frame(.25)
        complete = reader.snapshot()
        self.assertEqual(complete['metrics']['ack_received'], 1)
        self.assertEqual(complete['recent'][0]['one_way_ms'], 100)
        self.assertEqual(complete['recent'][0]['round_trip_ms'], 200)
        self.assertEqual(complete['metrics']['pending'], 0)

    def test_outage_expiry_and_timeout(self):
        reader = CaseReader(self.case)
        self.frame(.05)
        self.send('vehicle_1:1', 100.05)
        self.append(self.events, {'event': 'network_result',
            'message_id': 'vehicle_1:1->drone_1', 'status': 'expired'})
        failed = reader.snapshot()
        self.assertEqual(failed['metrics']['state_failed'], 1)
        self.assertEqual(failed['metrics']['expired'], 1)
        self.assertEqual(failed['metrics']['drone_received'], 0)
        self.assertEqual(failed['metrics']['pending'], 0)
        self.send('vehicle_1:2', 100.05)
        self.frame(3.1)
        timed_out = reader.snapshot()
        self.assertEqual(timed_out['metrics']['timeout'], 1)
        self.assertEqual(timed_out['metrics']['pending'], 0)

    def test_expired_and_departed_state_is_historical(self):
        reader = CaseReader(self.case)
        self.frame(.05)
        self.send('vehicle_1:1',100.05)
        self.append(self.events, {'event':'app_vehicle_state_received', 'message_id':'vehicle_1:1', 'sim_time_s':100.15})
        self.frame(.15)
        self.assertTrue(reader.snapshot()['latest_received']['vehicle_1']['fresh'])
        self.frame(1.2)
        snapshot = reader.snapshot()
        self.assertFalse(snapshot['latest_received']['vehicle_1']['fresh'])
        self.assertEqual(snapshot['per_vehicle']['vehicle_1']['received'],1)
        self.append(self.events, {'event':'app_vehicle_state_departed', 'message_id':'vehicle_1:1', 'sim_time_s':101.2})
        departed = reader.snapshot()
        self.assertEqual(departed['recent'][0]['status'],'departed')
        self.assertEqual(departed['metrics']['pending'],0)
        self.assertEqual(departed['metrics']['departed'],1)

    def test_queue_broker_deduplication_and_legacy_cancel(self):
        reader=CaseReader(self.case);self.frame(.05)
        self.send('vehicle_1:1',100.05)
        event=json.loads(self.events.read_text());event['event']='app_message_queued'
        original=self.events.read_text();self.events.write_text(json.dumps(event)+'\n'+original)
        self.assertEqual(reader.snapshot()['metrics']['sent'],1)
        self.append(self.events,{'event':'app_vehicle_state_departed','message_id':'vehicle_1:2',
                                'source':'vehicle_1','sim_time_s':100.05})
        snapshot=reader.snapshot()
        self.assertEqual(snapshot['metrics']['sent'],2)
        self.assertEqual(snapshot['metrics']['departed'],1)
        self.assertEqual(snapshot['per_vehicle']['vehicle_1']['sent'],2)

    def test_native_failure_before_first_frame_is_terminal(self):
        (self.case/'run_failure.json').write_text(json.dumps({'error':'CARLA RPC timeout'}))
        snap=CaseReader(self.case).snapshot()
        self.assertTrue(snap['finished'])
        self.assertTrue(snap['waiting'])
        self.assertEqual(snap['result_status'],'failed')
        self.assertEqual(snap['failure'],'CARLA RPC timeout')

    def test_native_failure_keeps_partial_counts_as_history(self):
        self.frame(.05);self.send('vehicle_1:1',100.05)
        self.append(self.events,{'event':'app_vehicle_state_received','message_id':'vehicle_1:1','sim_time_s':100.05})
        (self.case/'run_failure.json').write_text(json.dumps({'error':'native abort'}))
        snap=CaseReader(self.case).snapshot()
        self.assertTrue(snap['finished'])
        self.assertEqual(snap['metrics']['drone_received'],1)
        self.assertFalse(snap['latest_received']['vehicle_1']['fresh'])

    def test_incomplete_jsonl_waits_for_newline(self):
        reader = CaseReader(self.case)
        self.frame(.05)
        with self.events.open('wb') as stream:
            stream.write(b'{"event":"sent"')
        self.assertEqual(reader.snapshot()['metrics']['sent'], 0)
        with self.events.open('ab') as stream:
            stream.write(b',"message":{"message_id":"vehicle_1:1","type":"vehicle.state",'
                         b'"source":"vehicle_1","destination":"drone_1",'
                         b'"send_sim_time_s":100.05,"ttl_s":1,"payload":{}}}\n')
        self.assertEqual(reader.snapshot()['metrics']['sent'], 1)


if __name__ == '__main__':
    unittest.main()
