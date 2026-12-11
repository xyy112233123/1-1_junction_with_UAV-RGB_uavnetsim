"""Pinned original PPOTFPolicy and explicit per-policy RNG graphs."""
from common import *
import numpy as np,gym,tensorflow as tf
from ray.rllib.agents.ppo.ppo import DEFAULT_CONFIG
from ray.rllib.agents.ppo.ppo_policy import PPOTFPolicy
from ray.rllib.policy.sample_batch import SampleBatch
from ray.rllib.evaluation.postprocessing import compute_advantages
class Policies:
 def __init__(self,init_seed,tl_seed,cav_seed):
  self.p={};self.sessions={};self.graphs={}
  for name,dim,space,seed in [('TL',52,gym.spaces.Discrete(2),tl_seed),('CAV',9,gym.spaces.Box(-3,3,(1,),dtype=np.float32),cav_seed)]:
   np.random.seed(int(init_seed)+(0 if name=='TL' else 1));graph=tf.Graph()
   with graph.as_default():
    # Weight seed is independent of action sampling seed: model created using init_seed,
    # then action stream seeded via explicit numpy distribution below.
    tf.set_random_seed(int(init_seed)+(0 if name=='TL' else 1));session=tf.Session(config=tf.ConfigProto(intra_op_parallelism_threads=1,inter_op_parallelism_threads=1))
    with session.as_default():
     cfg=dict(DEFAULT_CONFIG);cfg.update(CONFIG['ppo']);cfg['model']=dict(DEFAULT_CONFIG['model'],**CONFIG['ppo']['model']);cfg.pop('batch_note',None);cfg.pop('normalize_advantage',None);cfg.pop('minibatch_shuffle',None)
     p=PPOTFPolicy(gym.spaces.Box(-np.inf,np.inf,(dim,),dtype=np.float32),space,cfg);session.run(tf.global_variables_initializer())
   self.p[name]=p;self.graphs[name]=graph;self.sessions[name]=session
  self.rng={'TL':np.random.RandomState(int(tl_seed)),'CAV':np.random.RandomState(int(cav_seed))}
 def call(self,name,method,*args,**kw):
  with self.graphs[name].as_default(),self.sessions[name].as_default():return getattr(self.p[name],method)(*args,**kw)
 def act(self,name,obs,deterministic=False):
  _,_,info=self.call(name,'compute_single_action',obs,[],clip_actions=False)
  logits=np.asarray(info['behaviour_logits'],dtype=float).reshape(-1)
  if name=='TL':
   prob=np.exp(logits-np.max(logits));prob/=sum(prob);a=int(np.argmax(prob)) if deterministic else int(self.rng[name].choice(2,p=prob));lp=float(np.log(prob[a]))
  else:
   mu,logstd=np.split(logits,2);a=mu if deterministic else mu+np.exp(logstd)*self.rng[name].normal(size=mu.shape);lp=float(np.sum(-.5*((a-mu)/np.exp(logstd))**2-logstd-.5*np.log(2*np.pi)));a=np.asarray(a,dtype=np.float32)
  info['action_logp']=lp;return a,info
 def full_state(self):
  result={}
  for n in self.p:
   with self.graphs[n].as_default(),self.sessions[n].as_default():
    variables=tf.global_variables();result[n]=dict(variables={v.name:x for v,x in zip(variables,self.sessions[n].run(variables))},kl_coeff_val=self.p[n].kl_coeff_val,rng=self.rng[n].get_state())
  return result
 def save(self,out):
  import pickle
  with Path(out).open('xb') as f:pickle.dump(self.full_state(),f,protocol=4)
 def restore(self,path):
  import pickle
  with Path(path).open('rb') as f:states=pickle.load(f)
  for n in self.p:
   with self.graphs[n].as_default(),self.sessions[n].as_default():
    variables=tf.global_variables();assert set(states[n]['variables'])=={v.name for v in variables}
    self.sessions[n].run([v.assign(states[n]['variables'][v.name]) for v in variables]);self.p[n].kl_coeff_val=states[n]['kl_coeff_val'];self.rng[n].set_state(states[n]['rng'])
 def close(self):
  for s in self.sessions.values():s.close()
