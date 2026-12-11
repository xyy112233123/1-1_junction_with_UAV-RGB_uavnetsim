import unittest

from .driver import NoLearningController, idm_acceleration
from .map_adapter import Lane
from .observation_adapter import ObservationAdapter, collapse_duplicate_tracks


LANE = Lane(3, 0, 4, 'straight', (0., 0.), (1., 0.), 4., 'signal_1')


def track(tid, distance, speed=4., status='valid'):
    return dict(track_id=tid, world_xy_m=[-distance, 0.], speed_m_s=speed,
                velocity_xy_m_s=[speed, 0.], status=status)


class ControlTests(unittest.TestCase):
    def test_overlapping_visual_duplicates_do_not_create_false_leader(self):
        front = dict(track(1, 12.), bbox=[10., 10., 30., 40.],
                     sample_count=7, confidence=.9)
        duplicate = dict(track(2, 14.7, status='warming_up'),
                         bbox=[12., 35., 31., 64.], sample_count=2,
                         confidence=.4)
        rear = dict(track(3, 20.), bbox=[12., 80., 30., 110.],
                    sample_count=7, confidence=.9)
        rows = collapse_duplicate_tracks([duplicate, rear, front], [LANE])
        self.assertEqual({row['track_id'] for row in rows}, {1, 3})
        state = ObservationAdapter([LANE]).update(0., rows, coverage=[LANE.key])
        self.assertEqual(state['lanes'][0]['vehicle_count'], 2)
        self.assertTrue(next(row for row in state['vehicles'] if row['track_id'] == 3)['net_gap_valid'])

    def test_tiny_nearby_box_does_not_become_false_leader(self):
        large = dict(track_id=39, world_xy_m=(-7.4, 0.),
                     bbox=(982, 408, 1011, 465), status='valid')
        tiny = dict(track_id=47, world_xy_m=(-3.1, 0.),
                    bbox=(977, 469, 985, 482), status='valid')
        rows = collapse_duplicate_tracks([tiny, large], [LANE])
        self.assertEqual([row['track_id'] for row in rows], [39])

    def test_similar_scale_cars_at_safe_spacing_remain_separate(self):
        front = dict(track(61, 6.0), bbox=[10., 10., 30., 40.])
        rear = dict(track(62, 11.0), bbox=[10., 45., 30., 75.])
        rows = collapse_duplicate_tracks([front, rear], [LANE])
        self.assertEqual({row['track_id'] for row in rows}, {61, 62})

    def test_close_same_lane_tracks_without_box_overlap_are_duplicates(self):
        large = dict(track(27, 6.4), bbox=[10., 10., 32., 38.],
                     sample_count=7, confidence=.9)
        small = dict(track(91, 3.5), bbox=[12., 40., 29., 62.],
                     sample_count=2, confidence=.6)
        rows = collapse_duplicate_tracks([small, large], [LANE])
        self.assertEqual([row['track_id'] for row in rows], [27])

    def test_larger_warming_track_wins_over_shifted_old_track(self):
        old = dict(track(49, 13.0), bbox=[1020., 375., 1043., 403.],
                   sample_count=7, confidence=.9)
        fresh = dict(track(59, 10.4, status='warming_up'),
                     bbox=[1015., 397., 1041., 429.],
                     sample_count=2, confidence=.5)
        rows = collapse_duplicate_tracks([old, fresh], [LANE])
        self.assertEqual([row['track_id'] for row in rows], [59])

    def test_fields_and_masks(self):
        adapter = ObservationAdapter([LANE])
        a = adapter.update(0., [track(1, 5), track(2, 15)], coverage=[LANE.key])
        self.assertEqual(a['lanes'][0]['vehicle_count'], 2)
        rear = next(row for row in a['vehicles'] if row['track_id'] == 2)
        self.assertEqual(rear['leader_track_id'], 1)
        self.assertAlmostEqual(rear['net_gap_m'], 5.3)
        self.assertFalse(rear['acceleration_valid'])
        b = adapter.update(.3, [track(1, 5, 3.), track(2, 15, 3.)], coverage=[LANE.key])
        self.assertTrue(b['vehicles'][0]['acceleration_valid'])
        missing = adapter.update(.6, [track(1, 5)], coverage=[])
        self.assertIsNone(missing['lanes'][0]['vehicle_count'])
        self.assertFalse(missing['vehicles'][0]['leader_relation_valid'])

    def test_persistent_selection_release_and_handoff(self):
        adapter = ObservationAdapter([LANE])
        controller = NoLearningController([LANE])
        identities = {1: ('cav_a', 'CAV'), 2: ('cav_b', 'CAV'), 3: ('hdv_c', 'HDV')}
        def step(t, rows, connected=()):
            state = adapter.update(t, rows, identities, [LANE.key])
            return controller.step(state, {'signal_1': 'Green'}, connected)
        first = step(0., [track(1, 8), track(2, 18), track(3, 3)])
        self.assertEqual(first['selection']['slots'][LANE.key]['logical_id'], 'cav_a')
        session = first['selection']['slots'][LANE.key]['session_id']
        second = step(.3, [track(1, 6), track(2, 10), track(3, 2)])
        self.assertEqual(second['selection']['slots'][LANE.key]['session_id'], session)
        self.assertFalse(second['selection']['events'])
        pending = step(.45, [track(1, -3), track(2, 9)])
        self.assertEqual(pending['selection']['slots'][LANE.key]['session_id'], session)
        self.assertTrue(any(cmd['logical_vehicle_id'] == 'cav_a' for cmd in pending['commands']))
        crossed = step(.6, [track(1, -3), track(2, 8)], ['cav_a'])
        self.assertEqual(crossed['selection']['slots'][LANE.key]['logical_id'], 'cav_b')
        self.assertEqual([e['event'] for e in crossed['selection']['events']], ['release', 'select'])
        self.assertEqual(crossed['selection']['events'][0]['reason'], 'crossed_into_connector')
        self.assertNotEqual(crossed['selection']['slots'][LANE.key]['session_id'], session)
        lost = step(.9, [track(2, 7, status='warming_up')])
        self.assertEqual(lost['selection']['slots'][LANE.key]['logical_id'], 'cav_b')
        self.assertFalse(next(cmd for cmd in lost['commands']
                              if cmd['logical_vehicle_id'] == 'cav_b')['valid'])

    def test_invalid_front_cav_keeps_lane_until_connector_handoff(self):
        adapter = ObservationAdapter([LANE])
        controller = NoLearningController([LANE])
        ids = {1: ('cav_a', 'CAV'), 2: ('cav_b', 'CAV')}
        def step(t, rows, connected=()):
            return controller.step(adapter.update(t, rows, ids, [LANE.key]),
                                   {'signal_1': 'Green'}, connected)
        warming = step(0., [track(1, 8, status='warming_up'), track(2, 18)])
        self.assertEqual(warming['selection']['slots'], {})
        first = step(.05, [track(1, 8), track(2, 18)])
        session = first['selection']['slots'][LANE.key]['session_id']
        invalid = step(.1, [track(1, 8, status='warming_up'), track(2, 18)])
        self.assertEqual(invalid['selection']['slots'][LANE.key]['session_id'], session)
        self.assertFalse(next(cmd for cmd in invalid['commands']
                              if cmd['logical_vehicle_id'] == 'cav_a')['valid'])
        self.assertTrue(all(cmd['control_session_id'] is None for cmd in invalid['commands']
                            if cmd['logical_vehicle_id'] == 'cav_b'))
        missing = step(.2, [track(2, 18)])
        self.assertEqual(missing['selection']['slots'][LANE.key]['session_id'], session)
        handed = step(.3, [track(2, 18)], ['cav_a'])
        self.assertEqual(handed['selection']['slots'][LANE.key]['logical_id'], 'cav_b')
        self.assertEqual([event['event'] for event in handed['selection']['events']],
                         ['release', 'select'])

    def test_fixed_red_and_idm(self):
        controller = NoLearningController([LANE])
        adapter = ObservationAdapter([LANE])
        state = adapter.update(0., [track(1, 8, 8.)], coverage=[LANE.key])
        red = controller.step(state, {'signal_1': 'Red'})['commands'][0]
        self.assertLess(red['target_acceleration_m_s2'], 0)
        self.assertEqual(idm_acceleration(0., 12.), 1.5)

    def test_connector_release_without_import_lane_match(self):
        controller = NoLearningController([LANE])
        adapter = ObservationAdapter([LANE])
        first = adapter.update(0., [track(1, 5), track(2, 12)],
                               {1: ('cav_a','CAV'), 2: ('cav_b','CAV')}, [LANE.key])
        controller.step(first, {'signal_1':'Green'})
        second = adapter.update(.3, [track(2, 8)], {2: ('cav_b','CAV')}, [LANE.key])
        result = controller.step(second, {'signal_1':'Green'}, ['cav_a'])
        self.assertEqual([e['event'] for e in result['selection']['events']], ['release','select'])
        self.assertEqual(result['selection']['events'][0]['reason'], 'crossed_into_connector')
        self.assertEqual(result['selection']['slots'][LANE.key]['logical_id'], 'cav_b')


if __name__ == '__main__':
    unittest.main()
