import unittest,pickle
from common import *
from engine import *
from policy import Policies,SampleBatch
from trainer import finish
TEST_OUT=B/'unit_runs'/os.environ.get('COTV_TEST_TAG',str(__import__('time').time_ns()));TEST_OUT.mkdir(parents=True,exist_ok=False)
class Tests(unittest.TestCase):
 def test_signal_three_seconds(self):
  s=Signal({'0':'GGrr','1':'rrGG'});s.request(1);self.assertEqual(s.state(),'yyrr');self.assertEqual(s.phase,1)
  for i in range(2):s.request(1);s.advance();self.assertTrue(s.yellow)
  s.advance();self.assertFalse(s.yellow);self.assertEqual(s.age,0);self.assertEqual(s.timer,3);self.assertEqual(s.state(),'rrGG');s.request(1);self.assertTrue(s.yellow)
 def test_original_rewards(self):
  from flow.core import rewards
  class Veh:
   def get_speed(self,ids):return [2,8,15]
   def get_realized_accel(self,v):return [-3,3,1][v]
  class E:pass
  e=E();e.sim_step=1;e.k=E();e.k.vehicle=Veh()
  want=rewards.min_delay_edge(e,[0,1,2],15)-1-rewards.stable_acceleration_positive_edge(e,[0,1,2])
  self.assertAlmostEqual(lane_reward([2,8,15],[-3,3,1]),want,places=12)
 def test_demand(self):
  d=table();self.assertEqual(len(d),70);self.assertEqual(len({r['vehicle_id'] for r in d}),70)
  for direction,n,start in [('NS',24,45),('EW',16,60),('SN',10,1),('WE',20,1)]:
   ts=sorted(float(r['depart_s']) for r in d if r['direction']==direction);self.assertEqual(len(ts),n);self.assertTrue(np.allclose(ts,np.arange(n)*300/n+start))
 def test_seed_exclusion(self):
  rows=list(csv.DictReader((B/'seed_schedule.csv').open()));seeds={int(r[k]) for r in rows for k in ['sumo','lane','tl_action','cav_action']}
  sealed={base+i for base in [122000000,122100000,122200000,122300000,122400000] for i in range(1,21)};self.assertFalse(seeds&sealed)
 def test_network(self):
  r=X.parse(str(B/'assets_01/network.net.xml')).getroot();cs=[c for c in r.findall('connection') if c.get('tl')];self.assertEqual(len(cs),8);self.assertTrue(all(c.get('dir')=='s' and c.get('fromLane')==c.get('toLane') for c in cs))
 def test_ttc_two_directions_one_event(self):
  from metrics import ttc
  path=TEST_OUT/'ttc_unit_fixture.xml'
  if not path.exists():path.write_text('<SSMLog><conflict ego="a" foe="b"><timeSpan values="1 2 4"/><TTCSpan values="2.0 3.0 2.0"/></conflict><conflict ego="b" foe="a"><timeSpan values="1 2 4"/><TTCSpan values="2.0 3.0 2.0"/></conflict></SSMLog>')
  r=ttc(path);self.assertEqual(r['ttc_original_directed_le3'],6);self.assertEqual(r['ttc_directed_lt3'],4);self.assertEqual(r['ttc_le3_dedup_events'],2);self.assertEqual(r['ttc_le3_exposure_s'],3)
 def test_initialization_repeatability(self):
  a=Policies(17,18,19);b=Policies(17,18,19)
  try:
   x=a.full_state();y=b.full_state();self.assertTrue(all(np.array_equal(x[n]['variables'][k],y[n]['variables'][k]) for n in x for k in x[n]['variables']))
  finally:a.close();b.close()
 def test_tl_optimizer_interface(self):
  p=Policies(27,28,29);rows=[]
  try:
   for i in range(16):
    x=np.ones(52,dtype=np.float32)*i/20;a,info=p.act('TL',x);rows.append(dict(prev_actions=0,prev_rewards=0.,obs=x,new_obs=x,actions=a,rewards=float(i%3-1),dones=i==15,vf_preds=info['vf_preds'],behaviour_logits=info['behaviour_logits'],action_logp=info['action_logp']))
   batch=finish(rows,0);batch['advantages']=(batch['advantages']-batch['advantages'].mean())/batch['advantages'].std();r=p.call('TL','learn_on_batch',batch);self.assertTrue(np.isfinite(r['learner_stats']['kl']))
  finally:p.close()
 def test_policy_batch_and_checkpoint(self):
  pol=Policies(7,8,9);rows=[]
  try:
   for i in range(16):
    obs=np.ones(9,dtype=np.float32)*i/20;a,info=pol.act('CAV',obs);mu,ls=info['behaviour_logits'];want=-.5*((float(a[0])-mu)/np.exp(ls))**2-ls-.5*np.log(2*np.pi);self.assertAlmostEqual(info['action_logp'],want,places=5)
    rows.append(dict(prev_actions=np.zeros(1,dtype=np.float32),prev_rewards=0.,obs=obs,new_obs=obs,actions=a,rewards=float(i%3-1),dones=i==15,vf_preds=info['vf_preds'],behaviour_logits=info['behaviour_logits'],action_logp=info['action_logp']))
   batch=finish(rows,0);self.assertTrue(np.isfinite(batch['advantages']).all());batch['advantages']=(batch['advantages']-batch['advantages'].mean())/batch['advantages'].std()
   before=pol.full_state();result=pol.call('CAV','learn_on_batch',batch);self.assertTrue(np.isfinite(result['learner_stats']['kl']))
   after=pol.full_state();self.assertTrue(any(not np.array_equal(before['CAV']['variables'][k],after['CAV']['variables'][k]) for k in before['CAV']['variables']))
   path=TEST_OUT/'unit_only_checkpoint.pkl'
   if path.exists():raise RuntimeError('Preserve prior tests, choose new test output')
   pol.save(path);pol.restore(path);restored=pol.full_state();self.assertTrue(all(np.array_equal(after[n]['variables'][k],restored[n]['variables'][k]) for n in after for k in after[n]['variables']))
   write(TEST_OUT/'unit_optimizer_evidence.json',dict(note='synthetic 16-row unit test only; never used for simulation or training start',stats=result,global_variables={n:list(v['variables']) for n,v in after.items()}))
  finally:pol.close()
if __name__=='__main__':unittest.main(verbosity=2)
