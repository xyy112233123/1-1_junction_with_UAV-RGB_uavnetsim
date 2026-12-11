import unittest,math
from link import Queue,Leases,Signal,target_speed
from metrics_micro import aggregate
class Static(unittest.TestCase):
 def test_delivery_and_copy(self):
  q=Queue();p={'source_tick':0,'a':[1]};q.send(0,3,'x',p);p['a'][0]=2
  self.assertEqual(list(q.pop(2)),[]);self.assertEqual(list(q.pop(3))[0][1]['a'],[1])
 def test_zero_cascade(self):
  q=Queue();q.send(0,0,'frame',{});order=[]
  while q.q:
   kind,p=next(q.pop(0));order.append(kind)
   if kind=='frame':q.send(0,0,'signal',{})
  self.assertEqual(order,['frame','signal'])
 def test_epoch_and_expiry(self):
  l=Leases();self.assertFalse(l.valid(0));self.assertTrue(l.replace(dict(source_tick=0,selected={'a':'car1'})));self.assertTrue(l.valid(169));self.assertFalse(l.valid(170))
  self.assertTrue(l.replace(dict(source_tick=100,selected={'a':'car2'})));self.assertFalse(l.replace(dict(source_tick=0,selected={'a':'car1'})));self.assertEqual(l.mapping,{'a':'car2'})
 def test_duplicate_lease_rejected(self):
  with self.assertRaises(AssertionError):Leases().replace(dict(source_tick=0,selected={'a':'car','b':'car'}))
 def test_acceleration_units(self):
  v=2
  for _ in range(100):v=target_speed(v,1)
  self.assertAlmostEqual(v,3,places=10);self.assertEqual(target_speed(.01,-3),0);self.assertEqual(target_speed(15,3),15)
 def test_yellow_local_timer(self):
  s=Signal({'0':'Ggrr','1':'rrGg'});self.assertTrue(s.request(1,3));self.assertEqual(s.state(),'yyrr')
  for t in range(4,303):s.advance(t);self.assertTrue(s.yellow);self.assertFalse(s.request(1,t))
  s.advance(303);self.assertFalse(s.yellow);self.assertEqual(s.age,0);self.assertTrue(s.request(1,303))
 def test_ttc_grids_and_cutoff(self):
  rows=[('a','b',i/100.,3.) for i in range(200)]+[('b','a',i/100.,2.) for i in range(200)]+[('a','b',3.,1.),('a','b',720.,1.)]
  a=aggregate(rows);self.assertEqual(a['ttc_original_directed_le3'],5);self.assertEqual(a['ttc_deduplicated_events'],2);self.assertAlmostEqual(a['ttc_exposure_seconds'],2.01)
 def test_clear_not_missing(self):
  from pathlib import Path
  s=Path(__file__).with_name('engine.py').read_text();self.assertIn("assert info['leader_status'] in ['PRESENT','CLEAR']",s);self.assertNotIn('learn_on_batch',s)
if __name__=='__main__':unittest.main(verbosity=2)
