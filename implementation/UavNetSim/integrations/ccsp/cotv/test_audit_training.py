import json
import tempfile
import unittest
from pathlib import Path

from .audit_training import audit


class TrainingAuditTests(unittest.TestCase):
    def test_pending_wait_and_terminal_demand_reconcile(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            demand = [dict(demand_id=name) for name in ('spawned', 'blocked', 'late')]
            manifest = dict(status='complete', cleanup_errors=[], tick_s=.05,
                seconds=1., demand=demand, vehicles=[dict(demand_id='spawned')],
                departures=[], pending_demand_ids=['blocked', 'late'],
                demand_sha256='test', phase_constraints_s=dict(min_green=10.,
                    max_green=30., yellow=3., all_red=29.))
            (output/'manifest.json').write_text(json.dumps(manifest))
            frame = dict(frame=1, phase_info=dict(index=0, stage='Green',
                signal_id='signal_0'), signal_states={'signal_0':'Green'},
                crossings=[], collisions=[], applied=[dict(distance_to_stop_m=10.,
                    speed_m_s=0.)], pending_arrived=1, terminal_unresolved=3,
                tick_reward=-15.1, observed=dict(observation=dict(lanes=[])))
            (output/'frames.jsonl').write_text(json.dumps(frame)+'\n')
            result = audit(output)
            self.assertTrue(result['passed'])
            self.assertEqual(result['metrics']['pending_waiting_vehicle_s'], .05)
            self.assertEqual(result['metrics']['unspawned_count'], 2)
            self.assertEqual(result['metrics']['unfinished_count'], 1)
            self.assertEqual(result['metrics']['reward'], -15.1)


if __name__ == '__main__':
    unittest.main()
