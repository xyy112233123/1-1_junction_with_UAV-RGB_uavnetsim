"""Frozen UAV proxy experiment. Actors consume only delivered fields; no learning."""
import gzip,time,json,math
import numpy as np
from common import *
import legacy_setup as old
from link import Queue,Leases,Signal,target_speed
from metrics_micro import ttc
IN=old.IN;OUT=old.OUT;LANES=old.LANES;OUTLANES=old.OUTLANES

class Episode(old.Episode):
 def __init__(self,out,seeds,rows,pol,delay=3,group='D',end=720,assets=None):
  old.table=lambda:rows
  if assets is not None:old.ASSETS=Path(assets)
  super().__init__(out,seeds,True,group,40 if group=='A40' else 30)
  self.log.close();self.log=(self.out/'actions.jsonl').open('w')
  self.signal=Signal(self.signal.states);self.queue=Queue();self.leases=Leases();self.pol=pol;self.delay=delay;self.end=end;self.rows=rows
  self.tl_frame=None;self.signal_packet=None;self.commands={};self.last_control=set();self.known=set();self.departed=set();self.grants=0;self.fallbacks={};self.tl_calls=0;self.cav_calls=0;self.yellow_starts=[]
  self.messages=(self.out/'messages.jsonl').open('w');self.micro=gzip.open(str(self.out/'execution.jsonl.gz'),'wt');self.expected={d['vehicle_id'] for d in rows};self.closed=False
 def emit(self,kind,**kw):self.messages.write(json.dumps(dict(tick=self.tick,event=kind,**kw),sort_keys=True)+'\n')
 def sample(self):
  self.snapshot();rep=[];cavs={}
  for lane in LANES:
   v=self.selected.get(lane)
   if v:
    speed=self.c.vehicle.getSpeed(v);acc=self.c.vehicle.getAcceleration(v);dist=self.c.lane.getLength(lane)-self.c.vehicle.getLanePosition(v)
    rep.append([speed/15,(max(acc,-15)+15)/18,dist/300,dict(bot0_0=3,right0_0=2,top0_1=6,left1_0=7)[lane.rsplit('_',1)[0]]/7.])
    leader=self.c.vehicle.getLeader(v,300)
    if leader and leader[0] in self.ids:
     info=dict(leader_status='PRESENT',leader_speed=self.c.vehicle.getSpeed(leader[0]),gap=leader[1],leader_acc=self.c.vehicle.getAcceleration(leader[0]))
    else:info=dict(leader_status='CLEAR',leader_speed=None,gap=300.,leader_acc=15.)
    cavs[v]=dict(lane=lane,dist=dist,**info)
   else:rep.append([1,0,1,0])
  frame=dict(source_tick=self.tick,selected=dict(self.selected),cavs=cavs,tl_vehicle=np.array(rep).T.reshape(-1).tolist()+[len(self.by_lane[l])/40. for l in LANES+OUTLANES],coverage='proxy_full_entry_plus_native_leader300')
  self.queue.send(self.tick,self.delay,'TL_FRAME',frame);self.queue.send(self.tick,self.delay,'CAV_FRAME',frame)
  self.emit('UAV_SAMPLE',frame=frame)
 def tl_decide(self,f):
  assert f['source_tick']<=self.tick and self.tick<f['source_tick']+170
  self.tl_frame=f
  obs=np.asarray(f['tl_vehicle']+self.signal.fields()+[0 if self.signal.yellow else min(self.signal.age,120)/120.],np.float32);assert obs.shape==(52,) and np.isfinite(obs).all()
  action=0
  if self.group in ['B','D']:action=int(self.pol.act('TL',obs)[0]);self.tl_calls+=1
  before=self.signal.yellow
  requested=self.signal.request(action,self.tick) if self.group in ['B','D'] else False
  if requested:self.yellow_starts.append(self.tick/100.)
  self.c.trafficlight.setRedYellowGreenState('center0',self.signal.state())
  packet=dict(source_tick=self.tick,fields=self.signal.fields(),frame_source=f['source_tick'])
  self.queue.send(self.tick,self.delay,'SIGNAL',packet)
  self.log.write(json.dumps(dict(t=self.tick/100.,kind='TL',obs=obs.tolist(),action=action,effective_request=requested,yellow_before=before,yellow=self.signal.yellow,phase=self.signal.phase,green_age=self.signal.age,uav_source_tick=f['source_tick']))+'\n')
 def release(self,v,reason):
  if v in self.commands:self.commands.pop(v)
  if v in self.last_control and v in self.ids:self.c.vehicle.setSpeed(v,-1);self.releases+=1
  self.last_control.discard(v);self.fallbacks[reason]=self.fallbacks.get(reason,0)+1;self.emit('RELEASE',vehicle=v,reason=reason)
 def delivery(self):
  # Consume queue repeatedly so zero-delay cascades run TL before CAV in the same tick.
  while self.queue.q and self.queue.q[0][0]==self.tick:
   kind,p=next(self.queue.pop(self.tick));assert p['source_tick']<=self.tick
   self.emit('DELIVERY',message_kind=kind,source_tick=p['source_tick'],aoi_s=(self.tick-p['source_tick'])/100.)
   if kind=='TL_FRAME':self.tl_decide(p)
   elif kind=='CAV_FRAME':
    if self.leases.replace(p):
     keep=set(p['selected'].values())
     for v in list(self.commands):
      if v not in keep:self.release(v,'slot_replaced')
     self.grants+=len(keep) if self.group=='D' else 0
   elif kind=='SIGNAL':self.signal_packet=p;self.cav_decide()
 def cav_decide(self):
  if self.group!='D':return
  p=self.signal_packet;f=self.leases.frame
  if not self.leases.valid(self.tick) or p is None or self.tick>=p['source_tick']+170:return
  # A signal reply must correspond to the same frame; no mixing old authorization with new TL response.
  if p['frame_source']!=f['source_tick']:return
  for lane,v in sorted(self.leases.mapping.items()):
   if v not in self.ids:continue
   info=f['cavs'][v];speed=self.c.vehicle.getSpeed(v);acc=self.c.vehicle.getAcceleration(v)
   assert info['leader_status'] in ['PRESENT','CLEAR']
   relative=(info['leader_speed']-speed)/15. if info['leader_status']=='PRESENT' else 1.
   obs=np.asarray([info['dist']/300.,speed/15.,acc/3.,relative,info['gap']/300.,info['leader_acc']/3.]+p['fields'],np.float32)
   assert obs.shape==(9,) and np.isfinite(obs).all()
   raw=float(np.asarray(self.pol.act('CAV',obs)[0]).reshape(-1)[0]);assert math.isfinite(raw)
   self.commands[v]=dict(command=float(np.clip(raw,-3,3)),lane=lane,epoch=f['source_tick'],signal_source=p['source_tick']);self.cav_calls+=1
   self.log.write(json.dumps(dict(t=self.tick/100.,kind='CAV',vehicle=v,lane=lane,obs=obs.tolist(),raw=raw,command=self.commands[v]['command'],uav_source_tick=f['source_tick'],signal_source_tick=p['source_tick']))+'\n')
 def actuate(self):
  used=set()
  for v,cmd in sorted(list(self.commands.items())):
   reason=None
   if v not in self.ids:reason='arrived_or_absent'
   elif not self.leases.valid(self.tick):reason='obs_or_grant_expired'
   elif self.signal_packet is None or self.tick>=cmd['signal_source']+170:reason='signal_expired'
   elif self.leases.mapping.get(cmd['lane'])!=v:reason='superseded_epoch'
   elif self.tick>=cmd['epoch']+170:reason='command_observation_expired'
   else:
    lane=self.c.vehicle.getLaneID(v)
    if lane!=cmd['lane']:reason='lane_change_or_crossed_stopline'
    elif lane in used:raise AssertionError('two controlled cars in physical lane')
   if reason:self.release(v,reason);continue
   used.add(cmd['lane']);speed=self.c.vehicle.getSpeed(v);target=target_speed(speed,cmd['command']);self.c.vehicle.setSpeed(v,target);self.last_control.add(v);self.executions+=1
   self.micro.write(json.dumps(dict(tick=self.tick,vehicle=v,lane=cmd['lane'],epoch=cmd['epoch'],speed=speed,command=cmd['command'],target_speed=target),sort_keys=True)+'\n')
 def run(self):
  for self.tick in range(int(self.end*100)):
   self.ids=set(self.c.vehicle.getIDList())
   for v in self.ids-self.known:
    self.c.vehicle.setSpeedMode(v,25);self.c.vehicle.setLaneChangeMode(v,1621);self.departed.add(v)
   self.known=set(self.ids)
   oldstate=self.signal.state();was_yellow=self.signal.yellow;self.signal.advance(self.tick)
   if was_yellow and not self.signal.yellow:self.emit('YELLOW_END',phase=self.signal.phase)
   if self.group in ['A30','A40'] and not self.signal.yellow and self.signal.age>=self.green:
    self.signal.request(1,self.tick);self.yellow_starts.append(self.tick/100.)
   if oldstate!=self.signal.state():self.c.trafficlight.setRedYellowGreenState('center0',self.signal.state())
   if hasattr(self,'before_sample'):self.before_sample()
   if self.tick%1000==0:write(self.out/'PROGRESS.json',dict(tick=self.tick,sim_time_s=self.tick/100.,end_s=self.end,wall_seconds=time.monotonic()-self.started))
   if self.tick%100==0:self.sample()
   self.delivery();self.actuate();self.c.simulationStep()
   self.collisions+=self.c.simulation.getCollidingVehiclesNumber();self.teleports+=self.c.simulation.getStartingTeleportNumber()
   if self.collisions or self.teleports:raise RuntimeError('hard stop: collision or teleport')
  return self.finish()
 def finish(self):
  self.log.close();self.messages.close();self.micro.close();self.c.close();self.closed=True
  trips=old.X.parse(str(self.out/'tripinfo.xml')).getroot().findall('tripinfo');ids=[x.get('id') for x in trips];complete=len(ids)==len(self.expected) and set(ids)==self.expected
  r=dict(group=self.group,seeds=self.seeds,arrived=len(ids),expected=len(self.expected),complete=complete,missing_ids=sorted(self.expected-set(ids)),collisions=self.collisions,teleports=self.teleports,executions=self.executions,cav_calls=self.cav_calls,tl_calls=self.tl_calls,grants=self.grants,releases=self.releases,fallbacks=self.fallbacks,wall_seconds=time.monotonic()-self.started,step_length=.01,one_way_delay_ms=self.delay*10,policy_sampling='stochastic',observation_backend='sumo_uav_proxy_no_RGB_no_E2_no_radar',authorization_s=2,vehicle_obs_s=1.7,counts_s=2,signal_s=1.7,yellow_starts=self.yellow_starts,native_sha=sha(NATIVE),accel=3,decel=3,emergencyDecel=4.5,speedMode=25,high_frequency_execution_log='execution.jsonl.gz',end=self.end)
  if complete:
   km=sum(float(x.get('routeLength')) for x in trips)/1000.;dur=[float(x.get('duration')) for x in trips];em=[x.find('emissions') for x in trips]
   r.update(TT=float(np.mean(dur)),P95=float(np.percentile(dur,95)),delay=float(np.mean([float(x.get('duration'))-float(x.get('routeLength'))/15. for x in trips])),timeLoss=float(np.mean([float(x.get('timeLoss')) for x in trips])),waitingTime=float(np.mean([float(x.get('waitingTime')) for x in trips])),route_km=km)
   if all(x is not None for x in em):r.update(fuel_L_per_100km=sum(float(x.get('fuel_abs')) for x in em)/km/7420.,co2_g_per_km=sum(float(x.get('CO2_abs')) for x in em)/1000/km)
  r.update(ttc(self.out/'ssm.xml',self.end));r['ttc_exposure_per_vehicle_km']=r['ttc_exposure_seconds']/r['route_km'] if complete else None
  write(self.out/'episode.json',r);return r
 def abort(self):
  if not self.closed:
   for f in [self.log,self.messages,self.micro]:
    try:f.close()
    except Exception:pass
   try:self.c.close()
   except Exception:pass
   self.closed=True
