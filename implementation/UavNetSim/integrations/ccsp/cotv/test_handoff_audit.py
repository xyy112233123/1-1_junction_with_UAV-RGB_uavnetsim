import unittest

from .audit_full import physical_handoffs


class HandoffAuditTests(unittest.TestCase):
    def test_physical_crossing_and_rear_control_prove_handoff(self):
        lane = [26, 0, 5, 'straight']
        demand = [dict(kind='CAV', lane_key=lane, demand_id='front',
                       logical_vehicle_id='cav_front', spawn_distance_m=18.),
                  dict(kind='CAV', lane_key=lane, demand_id='rear',
                       logical_vehicle_id='cav_rear', spawn_distance_m=32.)]
        crossings = [dict(demand_id='front', elapsed_s=100.)]
        events = [dict(event='release', lane_key=lane,
                       logical_vehicle_id='cav_front',
                       reason='missing_or_changed_lane', elapsed_s=99.8),
                  dict(event='select', lane_key=lane,
                       logical_vehicle_id='cav_rear', elapsed_s=99.8)]
        controlled = {'cav_rear': [100. + .05 * i for i in range(10)]}
        handoffs, evidence = physical_handoffs(demand, crossings, events, controlled)
        self.assertEqual(handoffs, {tuple(lane)})
        self.assertTrue(evidence[str(tuple(lane))]['passed'])
        handoffs, _ = physical_handoffs(demand, crossings, events,
                                        {'cav_rear': controlled['cav_rear'][:9]})
        self.assertFalse(handoffs)


if __name__ == '__main__':
    unittest.main()
