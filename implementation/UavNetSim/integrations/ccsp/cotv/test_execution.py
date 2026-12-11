import unittest

from .execution import choose_command, fallback_idm, longitudinal_actuation


class ExecutionTests(unittest.TestCase):
    def test_current_identity_required_and_expiry(self):
        command = dict(logical_vehicle_id='cav_1', mode='CAV_RULE',
                       control_session_id=2, valid=True, target_acceleration_m_s2=-1.)
        sample = dict(sample_sim_time_s=1., association_actor_ids={'cav_1': 1}, commands=[command])
        self.assertIs(choose_command(1, 'cav_1', sample, 1.1), command)
        self.assertIsNone(choose_command(2, 'cav_1', sample, 1.1))
        self.assertIsNone(choose_command(1, 'cav_1', sample, 1.2))
        self.assertIsNone(choose_command(1, 'cav_1', {**sample, 'association_actor_ids': {}}, 1.1))

    def test_red_stop_and_actuation(self):
        self.assertLess(fallback_idm(5., 8., 4.7, signal='Red'), 0)
        throttle, brake = longitudinal_actuation(-2., 5.)
        self.assertEqual(throttle, 0.)
        self.assertGreater(brake, 0.)


if __name__ == '__main__':
    unittest.main()
