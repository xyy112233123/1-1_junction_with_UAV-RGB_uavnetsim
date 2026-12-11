import unittest,io,json
import numpy as np
from engine import Episode
from link import Leases,Signal
class Vehicle:
 def getSpeed(self,v):return 6.
 def getAcceleration(self,v):return .3
class C:
 vehicle=Vehicle()
class Policy:
 def act(self,name,obs):self.name=name;self.obs=obs;return np.array([.4]),None
class Adapter(unittest.TestCase):
 def setup_ep(self):
  e=object.__new__(Episode);e.tick=106;e.group='D';e.c=C();e.ids={'car'};e.leases=Leases();e.leases.replace(dict(source_tick=100,selected={'lane':'car'},cavs={'car':dict(dist=123.,leader_status='PRESENT',leader_speed=8.,gap=12.,leader_acc=-.6)}));e.signal_packet=dict(source_tick=103,frame_source=100,fields=[0,1,0]);e.pol=Policy();e.commands={};e.cav_calls=0;e.log=io.StringIO();e.messages=io.StringIO();return e
 def test_consumed_sources_and_dimensions(self):
  e=self.setup_ep();e.cav_decide();self.assertEqual(len(e.pol.obs),9);np.testing.assert_allclose(e.pol.obs,[123/300.,6/15.,.3/3.,2/15.,12/300.,-.6/3.,0,1,0],rtol=1e-6);self.assertEqual(e.cav_calls,1)
 def test_signal_missing_no_decision(self):
  e=self.setup_ep();e.signal_packet=None;e.cav_decide();self.assertEqual(e.cav_calls,0)
 def test_expired_no_decision(self):
  e=self.setup_ep();e.tick=270;e.cav_decide();self.assertEqual(e.cav_calls,0)
 def test_frame_signal_mismatch_no_decision(self):
  e=self.setup_ep();e.signal_packet['frame_source']=0;e.cav_decide();self.assertEqual(e.cav_calls,0)
 def test_unknown_never_clear(self):
  e=self.setup_ep();e.leases.frame['cavs']['car']['leader_status']='UNKNOWN'
  with self.assertRaises(AssertionError):e.cav_decide()
 def test_actual_logging_signature(self):
  e=self.setup_ep();e.emit('DELIVERY',message_kind='TL_FRAME');self.assertEqual(json.loads(e.messages.getvalue())['message_kind'],'TL_FRAME')
if __name__=='__main__':unittest.main(verbosity=2)
