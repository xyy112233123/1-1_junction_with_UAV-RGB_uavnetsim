import json
import unittest
from pathlib import Path

from .full_protocol import FixedSignal, demand_hash, fixed_demand, merge_release_offsets, route_catalog
from .map_adapter import load_lanes


CCSP = Path('/ssd/xyy/for_carla/custom_maps/ccsp')


class FullProtocolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((CCSP/'runtime/junction353.json').read_text())
        cls.lanes = load_lanes(CCSP/'runtime/junction353.json', CCSP/'source/baidutest2test.xodr')

    def test_all_lanes_have_route_and_phase(self):
        routes, alternatives = route_catalog(self.config, self.lanes)
        self.assertEqual(len(routes), 16)
        self.assertEqual(sum(map(len, alternatives.values())), 17)
        signal = FixedSignal.from_config(self.config)
        self.assertEqual(signal.cycle_s, 600)
        self.assertEqual(set(signal.signal_ids), {lane.signal_id for lane in self.lanes})
        for i, movement in enumerate(signal.order):
            start = i * signal.phase_s
            self.assertEqual(signal.at(start)['movement'], movement)
            self.assertEqual(signal.at(start)['stage'], 'Green')
            self.assertEqual(signal.at(start+signal.green_s)['stage'], 'Yellow')
            self.assertEqual(signal.at(start+signal.green_s+signal.yellow_s)['stage'], 'AllRed')
            self.assertEqual(sum(state == 'Green' for state in signal.states(start).values()), 1)
            self.assertEqual(sum(state == 'Green' for state in signal.states(start+signal.green_s+signal.yellow_s).values()), 0)

    def test_demand_reproducible_and_balanced(self):
        first = fixed_demand(self.config, self.lanes, 353, 2, .5)
        second = fixed_demand(self.config, self.lanes, 353, 2, .5)
        self.assertEqual(demand_hash(first), demand_hash(second))
        self.assertEqual(len(first), 32)
        self.assertEqual(sum(row['kind'] == 'CAV' for row in first), 16)
        self.assertEqual({tuple(row['lane_key']) for row in first}, {lane.key for lane in self.lanes})

    def test_shared_exit_is_staggered(self):
        offsets = merge_release_offsets(self.config, self.lanes)
        self.assertEqual(offsets[(26, 4, 'straight')], 0.)
        self.assertEqual(offsets[(26, 5, 'straight')], 8.)
        self.assertEqual(sum(value > 0 for value in offsets.values()), 1)

    def test_second_right_exit_and_two_cavs_per_lane(self):
        demand = fixed_demand(self.config, self.lanes, 712, 3, .67, route_variant=1)
        right = [row for row in demand if row['route']['in_road'] == 3
                 and row['route']['in_lane'] == 6]
        self.assertEqual({(row['route']['out_road'], row['route']['out_lane'],
                           tuple(map(tuple, row['route']['connectors']))) for row in right},
                         {(23, 6, ((360, 1),))})
        for key in {tuple(row['lane_key']) for row in demand}:
            self.assertEqual(sum(tuple(row['lane_key']) == key and row['kind'] == 'CAV'
                                 for row in demand), 2)


if __name__ == '__main__':
    unittest.main()
