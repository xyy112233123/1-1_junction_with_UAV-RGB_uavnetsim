import unittest

from .audit_full import control_gap_reason, nearby_unassociated_track


class ControlGapReasonTests(unittest.TestCase):
    def test_nearby_track_diagnostic_requires_same_lane_and_no_identity(self):
        lane = [26, 0, 5, 'straight']
        observed = dict(camera_pose_valid=True, observation=dict(vehicles=[
            dict(track_id=1, logical_vehicle_id=None, lane_valid=True,
                 distance_valid=True, lane_key=lane, distance_to_stop_m=18.8),
            dict(track_id=2, logical_vehicle_id=None, lane_valid=True,
                 distance_valid=True, lane_key=[26, 0, 4, 'straight'],
                 distance_to_stop_m=18.)]))
        self.assertEqual(nearby_unassociated_track(observed, lane, 18.)['track_id'], 1)
        self.assertIsNone(nearby_unassociated_track(observed, lane, 14.))

    def test_distinct_fallback_causes(self):
        base = dict(observation=dict(sample_sim_time_s=10., vehicles=[dict(
            logical_vehicle_id='cav_1', longitudinal_speed_valid=True)]),
            camera_pose_valid=True, association_actor_ids={'cav_1': 7},
            selection=dict(slots={'lane': dict(logical_id='cav_1')}),
            commands=[dict(logical_vehicle_id='cav_1', mode='CAV_RULE',
                           control_session_id='session', valid=True)])
        self.assertEqual(control_gap_reason(7, 'cav_1', None, 10.05), 'no_observation_yet')
        self.assertEqual(control_gap_reason(7, 'cav_1', base, 10.2), 'command_expired')
        self.assertEqual(control_gap_reason(7, 'cav_1', base, 10.05,
                                            'crossed_into_connector'), 'normal_release')
        self.assertEqual(control_gap_reason(8, 'cav_1', base, 10.05), 'identity_mismatch')
        waiting = {**base, 'selection': dict(slots={str((26, 0, 5, 'straight')):
                   dict(logical_id='cav_ahead')})}
        self.assertEqual(control_gap_reason(7, 'cav_1', waiting, 10.05,
                                            lane_key=[26, 0, 5, 'straight']),
                         'waiting_for_lane_slot')
        self.assertEqual(control_gap_reason(7, 'cav_1',
            {**base, 'camera_pose_valid': False}, 10.05), 'observation_invalid')
        self.assertEqual(control_gap_reason(7, 'cav_1',
            {**base, 'association_actor_ids': {}, 'observation': dict(
                sample_sim_time_s=10., vehicles=[])}, 10.05), 'target_missing')
        invalid = {**base, 'commands':[dict(logical_vehicle_id='cav_1',
            mode='IDM', control_session_id=None, valid=False, reason='invalid_leader')]}
        self.assertEqual(control_gap_reason(7, 'cav_1', invalid, 10.05),
                         'command_invalid:invalid_leader')


if __name__ == '__main__':
    unittest.main()
