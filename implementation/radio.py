"""Physical ticks round receipt up to .01 s; no synthetic delay/success draw."""
import os,json,math
from common import B,write
from rpc import RPC
class Radio:
 def __init__(self,out,seed):
  self.out=out;self.records=[];self.frames={};self.previous={};self.sent=0;self.received=0;self.dropped=0;self.latencies=[];self.by_kind={};self.tick=0;self.closed=False
  env=dict(os.environ,PYTHONPATH=str(B/'UavNetSim'),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MPLCONFIGDIR=str(out/'mpl'))
  self.rpc=RPC([os.environ.get('COTV_RADIO_PYTHON', str(B.parent/'.runtime/radio/bin/python')),'-B',str(B/'radio_worker.py')],env,out/'radio_worker.log')
  self.positions={'uav':[300,300,450],'tl':[300,300,5]}
  self.manifest=self.rpc.ask(dict(op='init',output=str(out),seed=seed,positions=self.positions));write(out/'RADIO_RUNTIME_MANIFEST.json',self.manifest)
  self.tx=(out/'radio_submissions.jsonl').open('w')
 def submit(self,kind,src,dst,p,ttl=1.7):
  r=self.rpc.ask(dict(op='submit',kind=kind,source=src,destination=dst,payload=p,tick=self.tick,ttl=ttl))
  self.tx.write(json.dumps(dict(tick=self.tick,kind=kind,source=src,destination=dst,payload=p,**r))+'\n');self.sent+=int(r['accepted']);return r
 def advance(self,tick,positions):
  self.tick=tick;self.positions=positions;r=self.rpc.ask(dict(op='advance',tick=tick,positions=positions));self.records=[]
  for x in r['records']:
   k=x['kind'];s=self.by_kind.setdefault(k,dict(delivered=0,failed=0))
   if x['result']['status']=='delivered':
    assert x['source_tick']/100.<=x['result']['sim_time_s']<=tick/100.+1e-9
    self.received+=1;s['delivered']+=1;self.latencies.append(x['result']['sim_time_s']-x['source_tick']/100.);self.records.append(x)
   else:self.dropped+=1;s['failed']+=1
 def send(self,now,delay,kind,p):
  assert now==self.tick
  if kind=='TL_FRAME':self.frames[p['source_tick']]=p;self.submit(kind,'uav','tl',p)
  elif kind=='CAV_FRAME':
   # Each endpoint receives only its own observation/grant over a real unicast.
   for lane,v in sorted(p['selected'].items()):
    f=dict(source_tick=p['source_tick'],selected={lane:v},cavs={v:p['cavs'][v]})
    self.submit(kind,'uav',v,f)
   for lane,v in sorted(self.previous.items()):
    if p['selected'].get(lane)!=v:self.submit('REVOKE','uav',v,dict(source_tick=p['source_tick']))
   self.previous=dict(p['selected'])
  elif kind=='SIGNAL':
   for v in sorted(self.frames[p['frame_source']]['selected'].values()):self.submit(kind,'tl',v,p)
  else:raise ValueError(kind)
 def close(self):
  if self.closed:return
  self.rpc.close();self.tx.close();self.closed=True
  import numpy as np
  write(self.out/'radio_summary.json',dict(backend='UavNetSim.ExternalSession',sent=self.sent,delivered=self.received,failed=self.dropped,pending=self.sent-self.received-self.dropped,delivery_ratio=self.received/max(1,self.sent),by_kind=self.by_kind,latency_mean_s=float(np.mean(self.latencies)) if self.latencies else None,latency_p95_s=float(np.percentile(self.latencies,95)) if self.latencies else None,application_quantization_s=.01,added_fixed_delay_s=0,channel_mode='a2a',routing='Greedy',mac='CSMA_CA',tx_power_w=.1))
