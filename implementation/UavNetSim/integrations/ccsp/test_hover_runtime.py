"""Regression tests for departure conservation and ordered recording failures."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from hover_recording import OrderedWriter

class FakeBase:
    def _spawn(self, route, sim_time):
        return {'actor_id':7}


spec=importlib.util.spec_from_file_location('traffic_under_test',Path(__file__).with_name('hover_traffic.py'))
module=importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {'j353_traffic':SimpleNamespace(TrafficFlow=FakeBase)}):
    spec.loader.exec_module(module)


class RuntimeTests(unittest.TestCase):
    def flow(self, present=True):
        flow=module.TrafficFlow.__new__(module.TrafficFlow)
        car=Mock()
        car.get_location.return_value=SimpleNamespace(x=130,y=0)
        flow.vehicles={7:(car,{'out_road':1})}
        flow.bounding_boxes={7:object()}
        flow.stats=dict(spawned=1,despawned=0,explicit_departures=0,externally_removed=0,
                        actor_access_errors=0,events=[])
        snapshot=Mock();snapshot.find.return_value=object() if present else None
        flow.world=Mock();flow.world.get_snapshot.return_value=snapshot
        flow.config={'center':[0,0,0]};flow.map=Mock()
        flow.target=1;flow.last_spawn_sim_time=0;flow.spawn_every_s=10
        return flow,car,snapshot

    def test_cached_geometry_survives_actor_destruction(self):
        flow,car,_=self.flow()
        geometry=car.bounding_box
        flow._spawn({},0)
        # Later accesses can fail: truth logging must use the cached static object.
        car.get_location.side_effect=RuntimeError('destroyed actor')
        self.assertIs(flow.bounding_boxes[7],geometry)
        flow.update(1)
        self.assertIs(flow.bounding_boxes[7],geometry)

    def test_missing_actor_counted_exactly_once(self):
        flow,_,snapshot=self.flow(False)
        self.assertEqual(len(flow.reconcile(snapshot,1)),1)
        self.assertEqual(flow.reconcile(snapshot,2),[])
        self.assertEqual(flow.stats['externally_removed'],1)
        self.assertNotIn(7,flow.bounding_boxes)
        self.assertEqual(flow.stats['spawned']-flow.stats['despawned'],len(flow.vehicles))
        self.assertEqual(flow.stats['events'][0]['reason'],'actor_missing')

    def test_live_actor_rpc_failure_is_not_departure(self):
        flow,car,_=self.flow()
        car.get_location.side_effect=RuntimeError('temporary access failure')
        flow.update(1)
        self.assertIn(7,flow.vehicles)
        self.assertEqual(flow.stats['despawned'],0)
        self.assertEqual(flow.stats['actor_access_errors'],1)

    def test_failed_destroy_retains_ownership(self):
        flow,car,_=self.flow();car.destroy.return_value=False
        flow.update(1)
        self.assertIn(7,flow.vehicles)
        self.assertEqual(flow.stats['despawned'],0)

    def test_successful_destroy_balances_departures(self):
        flow,car,_=self.flow();car.destroy.return_value=True
        flow.update(1)
        self.assertFalse(flow.vehicles)
        self.assertEqual(flow.stats['explicit_departures'],1)
        self.assertEqual(flow.stats['spawned']-flow.stats['despawned'],0)

    def test_recording_order_and_complete_drain(self):
        writer=OrderedWriter(2);result=[]
        for i in range(20):writer.submit(result.append,i)
        writer.close()
        self.assertEqual(result,list(range(20)))
        with self.assertRaises(RuntimeError):writer.submit(result.append,21)

    def test_recording_failure_is_propagated(self):
        writer=OrderedWriter(1)
        def fail():raise OSError('disk full')
        writer.submit(fail)
        with self.assertRaises(OSError):writer.close()


if __name__=='__main__':unittest.main()
