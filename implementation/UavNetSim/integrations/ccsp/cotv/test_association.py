import unittest

from .association import CAVAssociator


def beacon(identifier, t, x, seq):
    return dict(logical_vehicle_id=identifier, sample_sim_time_s=t,
                self_xy_m=[x, 0.], seq=seq)


def track(identifier, x):
    return dict(track_id=identifier, world_xy_m=[x, 0.])


class AssociationTests(unittest.TestCase):
    def test_confirms_and_revokes_on_missing_or_ambiguous(self):
        matcher = CAVAssociator()
        for i in range(2):
            self.assertEqual(matcher.update(i*.1, [track(7, .4), track(8, 8.)],
                                            [beacon('cav_a', i*.1, 0., i)]), {})
        result = matcher.update(.2, [track(7, .4), track(8, 8.)], [beacon('cav_a', .2, 0., 2)])
        self.assertEqual(result[7]['logical_vehicle_id'], 'cav_a')
        self.assertNotIn(8, result)
        self.assertEqual(matcher.update(.3, [track(7, .4)], []), {})
        self.assertEqual(matcher.update(.4, [track(7, .4), track(8, -.2)],
                                        [beacon('cav_a', .4, 0., 4)]), {})

    def test_track_switch_and_stale_beacon_not_accepted(self):
        matcher = CAVAssociator()
        for i in range(3):
            matcher.update(i*.1, [track(7, 0.)], [beacon('cav_a', i*.1, 0., i)])
        self.assertEqual(matcher.update(.3, [track(9, 0.)],
            [beacon('cav_a', .3, 0., 3)])[9]['logical_vehicle_id'], 'cav_a')
        self.assertEqual(matcher.update(.4, [track(9, 0.)], [beacon('cav_a', .2, 0., 4)]), {})


    def test_unique_identity_survives_track_id_churn_during_confirmation(self):
        matcher = CAVAssociator()
        self.assertEqual(matcher.update(0., [track(7, .2)],
                                        [beacon('cav_a', 0., 0., 1)]), {})
        self.assertEqual(matcher.update(.1, [track(9, .3)],
                                        [beacon('cav_a', .1, 0., 2)]), {})
        result = matcher.update(.2, [track(11, .1)],
                                [beacon('cav_a', .2, 0., 3)])
        self.assertEqual(result[11]['logical_vehicle_id'], 'cav_a')
        self.assertEqual(matcher.update(.3, [track(11, .1), track(12, -.1)],
                                        [beacon('cav_a', .3, 0., 4)]), {})

    def test_duplicate_identity_and_replayed_sequence_revoke(self):
        matcher = CAVAssociator(confirmations=1)
        self.assertIn(7, matcher.update(0., [track(7, 0.)], [beacon('cav_a', 0., 0., 1)]))
        self.assertEqual(matcher.update(.1, [track(7, 0.)],
            [beacon('cav_a', .1, 0., 2), beacon('cav_a', .1, 0., 3)]), {})
        self.assertEqual(matcher.update(.2, [track(7, 0.)], [beacon('cav_a', .2, 0., 1)]), {})

    def test_duplicate_visual_track_id_is_not_matchable(self):
        matcher = CAVAssociator(confirmations=1)
        self.assertEqual(matcher.update(0., [track(7, 0.), track(7, .1)],
                                        [beacon('cav_a', 0., 0., 1)]), {})

    def test_projection_offset_matches_but_adjacent_lane_does_not(self):
        matcher = CAVAssociator(confirmations=1)
        matched = matcher.update(0., [track(7, 1.7), track(8, 3.5)],
                                 [beacon('cav_a', 0., 0., 1)])
        self.assertEqual(matched[7]['logical_vehicle_id'], 'cav_a')
        self.assertNotIn(8, matched)
        self.assertEqual(matcher.update(.1, [track(8, 3.5)],
                                        [beacon('cav_a', .1, 0., 2)]), {})


if __name__ == '__main__':
    unittest.main()
