"""Receive-driven RGB controller. Frozen actors, independent endpoint leases."""
import math,json
import numpy as np
from rgb_engine import Episode as RGB
from engine import LANES
from common import write
from radio import Radio
class Episode(RGB):
 def __init__(self,*args,**kwargs):
  super().__init__(*args,**kwargs)
  self.radio=Radio(self.out,self.seeds['radio']);self.queue=self.radio;self.endpoints={};self.signals={};self.last_tl=-1;self.cav_epochs={};self.revoke_epochs={}
 def positions(self):
  p={'uav':[300,300,450],'tl':[300,300,5]}
  for v in sorted(self.ids):p[v]=list(self.c.vehicle.getPosition(v))+[1.5]
  return p
 def before_sample(self):
  self.radio.advance(self.tick,self.positions())
  # Deliver identity beacons before image-time association; never use queued/failed beacons.
  for x in self.radio.records:
   if x['kind']=='BEACON':self.identity.accept(x['payload'],x['result']['sim_time_s'],self.tick/100.)
 def delivery(self):
  for x in self.radio.records:
   kind=x['kind'];p=x['payload'];src=p.get('source_tick',x['source_tick']);dst=x['destination']
   self.emit('DELIVERY',message_kind=kind,source_tick=src,recipient=dst,radio_received_s=x['result']['sim_time_s'],aoi_s=(self.tick-src)/100.,message_id=x['message_id'])
   if kind=='BEACON':continue
   if self.tick>=src+170:self.emit('DROP_EXPIRED_APPLICATION',message_kind=kind,recipient=dst,source_tick=src);continue
   if kind=='TL_FRAME':
    if src<=self.last_tl:continue
    self.last_tl=src;self.tl_decide(p)
   elif kind=='CAV_FRAME':
    old=self.endpoints.get(dst)
    if src<=self.revoke_epochs.get(dst,-1) or old and src<=old['source_tick']:continue
    self.endpoints[dst]=p;self.grants+=int(self.group=='D');self.cav_decide(dst)
   elif kind=='SIGNAL':
    old=self.signals.get(dst)
    if old and p['frame_source']<=old['frame_source']:continue
    self.signals[dst]=p;self.cav_decide(dst)
   elif kind=='REVOKE':
    self.revoke_epochs[dst]=max(src,self.revoke_epochs.get(dst,-1))
    if self.endpoints.get(dst,{}).get('source_tick',-1)<=src:self.endpoints.pop(dst,None);self.release(dst,'delivered_revoke')
 def cav_decide(self,v):
  if self.group!='D':return
  f=self.endpoints.get(v);p=self.signals.get(v)
  if f is None or p is None:return
  epoch=f['source_tick']
  if epoch!=p['frame_source'] or epoch<=self.cav_epochs.get(v,-1):return
  if self.tick>=epoch+170 or self.tick>=p['source_tick']+170 or v not in self.ids:return
  lane=list(f['selected'])[0];info=f['cavs'][v]
  # Vehicle locally knows its own lane only to reject an invalid authorization, not actor inputs.
  if self.c.vehicle.getLaneID(v)!=lane:return
  speed=self.c.vehicle.getSpeed(v);acc=self.c.vehicle.getAcceleration(v)
  relative=(info['leader_speed']-speed)/15. if info['leader_status']=='PRESENT' else 1.
  obs=np.asarray([info['dist']/300.,speed/15.,acc/3.,relative,info['gap']/300.,info['leader_acc']/3.]+p['fields'],np.float32)
  assert obs.shape==(9,) and np.isfinite(obs).all()
  raw=float(np.asarray(self.pol.act('CAV',obs)[0]).reshape(-1)[0]);assert math.isfinite(raw)
  self.commands[v]=dict(command=float(np.clip(raw,-3,3)),lane=lane,epoch=epoch,signal_source=p['source_tick']);self.cav_calls+=1;self.cav_epochs[v]=epoch
  self.log.write(json.dumps(dict(t=self.tick/100.,kind='CAV',vehicle=v,lane=lane,obs=obs.tolist(),raw=raw,command=self.commands[v]['command'],uav_source_tick=epoch,signal_source_tick=p['source_tick']))+'\n')
 def actuate(self):
  from link import target_speed
  used=set()
  for v,cmd in sorted(list(self.commands.items())):
   f=self.endpoints.get(v);p=self.signals.get(v);reason=None
   if v not in self.ids:reason='arrived_or_absent'
   elif f is None or self.tick>=f['source_tick']+170:reason='obs_or_grant_expired'
   elif p is None or self.tick>=cmd['signal_source']+170:reason='signal_expired'
   elif f['source_tick']!=cmd['epoch']:reason='superseded_endpoint_epoch'
   elif self.c.vehicle.getLaneID(v)!=cmd['lane']:reason='lane_change_or_crossed_stopline'
   if reason:self.release(v,reason);continue
   assert cmd['lane'] not in used,'conflicting live endpoint grants in same physical lane'
   used.add(cmd['lane']);speed=self.c.vehicle.getSpeed(v);target=target_speed(speed,cmd['command']);self.c.vehicle.setSpeed(v,target);self.last_control.add(v);self.executions+=1
   self.micro.write(json.dumps(dict(tick=self.tick,vehicle=v,lane=cmd['lane'],epoch=cmd['epoch'],speed=speed,command=cmd['command'],target_speed=target),sort_keys=True)+'\n')
 def finish(self):
  self.radio.close();r=super().finish();r.update(communication_backend='UavNetSim.ExternalSession',one_way_delay_ms=None,radio_seed=self.seeds['radio'],radio_summary=json.loads((self.out/'radio_summary.json').read_text()),decision_timing='once_per_1Hz_source_epoch_after_real_delivery',radio_config_sha=__import__('common').sha(__import__('common').B/'radio_scene/scene.json'));write(self.out/'episode.json',r);return r
 def abort(self):
  if hasattr(self,'radio'):self.radio.close()
  super().abort()
