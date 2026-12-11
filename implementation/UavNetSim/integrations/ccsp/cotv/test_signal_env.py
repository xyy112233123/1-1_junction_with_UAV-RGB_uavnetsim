import json
import unittest
from pathlib import Path

from .full_protocol import continuous_demand, demand_hash
from .map_adapter import load_lanes
from .signal_control import SignalActuator, merge_time_slot_hold, signal_reward
from .signal_env import SignalEnv, encode_observation
from .train_signal_ppo import ActorCritic, ppo_update


CCSP = Path('/ssd/xyy/for_carla/custom_maps/ccsp')


class SignalEnvironmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((CCSP/'runtime/junction353.json').read_text())
        cls.lanes = load_lanes(CCSP/'runtime/junction353.json', CCSP/'source/baidutest2test.xodr')

    def test_continuous_demand_seed_and_mix(self):
        first = continuous_demand(self.config, self.lanes, 701, 300, 300, .4)
        second = continuous_demand(self.config, self.lanes, 701, 300, 300, .4)
        other = continuous_demand(self.config, self.lanes, 901, 300, 300, .4)
        self.assertEqual(demand_hash(first), demand_hash(second))
        self.assertNotEqual(demand_hash(first), demand_hash(other))
        self.assertTrue(all(0 <= row['arrival_s'] < 300 for row in first))
        self.assertEqual({row['kind'] for row in first}, {'CAV', 'HDV'})
        self.assertEqual(len({row['demand_id'] for row in first}), len(first))
        light = continuous_demand(self.config, self.lanes, 701, 300, 120, 0.)
        heavy = continuous_demand(self.config, self.lanes, 701, 300, 480, 1.)
        self.assertLess(len(light), len(heavy))
        self.assertTrue(all(row['kind'] == 'HDV' for row in light))
        self.assertTrue(all(row['kind'] == 'CAV' for row in heavy))

    def test_signal_minimum_maximum_and_clearance(self):
        controller = SignalActuator(tuple(map(str, range(12))), tuple(map(str, range(12))),
                                    min_green_s=10, max_green_s=30, yellow_s=3, all_red_s=29)
        controller.request(1)
        for _ in range(199):
            controller.advance(.05)
        self.assertEqual(controller.at()['stage'], 'Green')
        controller.advance(.05)
        self.assertEqual(controller.at()['stage'], 'Yellow')
        for _ in range(60): controller.advance(.05)
        self.assertEqual(controller.at()['stage'], 'AllRed')
        self.assertTrue(all(state == 'Red' for state in controller.states().values()))
        for _ in range(580): controller.advance(.05)
        self.assertEqual(controller.at()['index'], 1)
        self.assertEqual(controller.at()['stage'], 'Green')
        for _ in range(600): controller.advance(.05)
        self.assertEqual(controller.at()['stage'], 'Yellow')

    def test_shared_exit_has_separate_approach_windows(self):
        primary = (26, 0, 4, 'straight')
        secondary = (26, 0, 5, 'straight')
        phase = dict(movement='26:straight', stage='Green', elapsed_in_phase_s=0.)
        self.assertFalse(merge_time_slot_hold(primary, phase, 'Green'))
        self.assertTrue(merge_time_slot_hold(secondary, phase, 'Green'))
        phase['elapsed_in_phase_s'] = 9.
        self.assertTrue(merge_time_slot_hold(primary, phase, 'Green'))
        self.assertTrue(merge_time_slot_hold(secondary, phase, 'Green'))
        phase['elapsed_in_phase_s'] = 14.
        self.assertTrue(merge_time_slot_hold(primary, phase, 'Green'))
        self.assertFalse(merge_time_slot_hold(secondary, phase, 'Green'))

    def test_invalid_vision_is_masked(self):
        keys = tuple(lane.key for lane in self.lanes)
        event = dict(observation=None, sim_time_s=0,
                     phase=dict(index=0, stage='Green', elapsed_in_phase_s=0))
        vector = encode_observation(event, keys)
        self.assertEqual(len(vector), SignalEnv.observation_size)
        self.assertEqual(vector[:96], [0.] * 96)
        lane = dict(lane_key=keys[0], coverage_valid=False,
                    count_valid=False, queue_valid=False,
                    vehicle_count=None, queue_count=None)
        event['observation'] = dict(sample_sim_time_s=0, lanes=[lane], vehicles=[])
        self.assertEqual(encode_observation(event, keys)[0:6], [0.] * 6)
        self.assertEqual(encode_observation(event, keys)[-1], 0.)
        lane.update(coverage_valid=True, count_valid=True, queue_valid=True,
                    vehicle_count=0, queue_count=0)
        self.assertEqual(encode_observation(event, keys)[0:6], [0., 0., 0., 1., 1., 0.])
        self.assertEqual(encode_observation(event, keys)[-1], 1.)

    def test_reward_counts_wait_departure_and_safety(self):
        applied = [dict(distance_to_stop_m=10., speed_m_s=0.),
                   dict(distance_to_stop_m=15., speed_m_s=.5),
                   dict(distance_to_stop_m=None, speed_m_s=0.)]
        crossings = [dict(signal_state='Green'), dict(signal_state='Red')]
        self.assertAlmostEqual(signal_reward(applied, 1, [object()], crossings),
                               5. - .1 - 200.)
        self.assertAlmostEqual(signal_reward(applied, 1, [object()], crossings,
            pending_arrived=3, terminal_unresolved=2), 5. - .1 - .15 - 10. - 200.)

    def test_ppo_parameters_change_and_can_reload(self):
        import tempfile
        import torch
        torch.manual_seed(3)
        model = ActorCritic()
        optimizer = torch.optim.Adam(model.parameters(), lr=3e-4)
        trajectory = [dict(observation=[float(i % 2)] * SignalEnv.observation_size,
                           action=i % 2, logprob=-.69, value=0., reward=float(i))
                      for i in range(8)]
        update = ppo_update(model, optimizer, trajectory, 0.)
        self.assertGreater(update['parameter_delta'], 0)
        with tempfile.TemporaryDirectory() as directory:
            checkpoint = Path(directory)/'model.pt'
            torch.save(model.state_dict(), checkpoint)
            loaded = ActorCritic()
            loaded.load_state_dict(torch.load(checkpoint, weights_only=True))
            sample = torch.zeros(SignalEnv.observation_size)
            self.assertTrue(torch.equal(model(sample)[0], loaded(sample)[0]))


if __name__ == '__main__':
    unittest.main()
