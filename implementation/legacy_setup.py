"""Isolated direct-TraCI execution adapter; no implicit learning or background jobs."""
import math,time,random,xml.etree.ElementTree as X
import numpy as np
from common import *
import traci
ASSETS=B/'assets_01'
IN=['bot0_0','right0_0','top0_1','left1_0']
OUT=['bot0_1','right1_0','top0_0','left0_0']
LANES=[e+'_'+str(i) for e in IN for i in range(2)]
OUTLANES=[e+'_'+str(i) for e in OUT for i in range(2)]
class Signal:
 def __init__(self,states):self.states=states;self.phase=0;self.yellow=False;self.timer=0;self.age=0
 def request(self,a):
  if not self.yellow and int(a):self.phase=1-self.phase;self.yellow=True;self.timer=0;self.age=0
 def state(self):return self.states[str(1-self.phase)].replace('G','y').replace('g','y') if self.yellow else self.states[str(self.phase)]
 def advance(self):
  if self.yellow:
   self.timer+=1
   if self.timer==3:self.yellow=False;self.age=0
  else:self.age+=1

def lane_reward(speeds,accels):
 eps=np.finfo(np.float32).eps;n=len(speeds)
 if not n:return 0.
 v=np.array(speeds);v=v[v>=-1e-6];v=np.minimum(v,15)
 delay=max((len(v)-sum((15-v)/15))/(len(v)+eps),0)
 penalty=np.linalg.norm(np.clip(np.maximum(accels,0)/9,0,1))/(math.sqrt(n)+eps)
 return float(delay-1-penalty)

class Episode:
 def __init__(self,out,seeds,ssm=False,group='D',green=30,phase_offset=0):
  self.out=Path(out);self.out.mkdir(parents=True,exist_ok=False);self.seeds=seeds;self.ssm=ssm;self.group=group;self.green=green;self.phase_offset=phase_offset
  assert sha(NATIVE)==EXPECTED_SHA
  from provenance import manifest
  write(self.out/'runtime_manifest.json',manifest())
  self.signal=Signal(json.loads((ASSETS/'network_manifest.json').read_text())['states']);self.t=0;self.prev=set();self.releases=0;self.executions=0;self.collisions=0;self.teleports=0
  rng=random.Random(int(seeds['lane']));r=X.Element('routes')
  vt=dict(id='veh',carFollowModel='IDM',accel='3',decel='3',emergencyDecel='4.5',length='5',tau='1',minGap='2.5',maxSpeed='15',speedFactor='1',speedDev='0.1',sigma='0.5',laneChangeModel='LC2013',emissionClass='HBEFA3/PC_G_EU4')
  v=X.SubElement(r,'vType',vt)
  if ssm:
   for k,val in {'has.ssm.device':'true','device.ssm.measures':'TTC','device.ssm.thresholds':'3.0','device.ssm.range':'50','device.ssm.extratime':'5','device.ssm.trajectories':'true','device.ssm.file':str(self.out/'ssm.xml')}.items():X.SubElement(v,'param',key=k,value=val)
  demand=[]
  for d in table():
   d=dict(d);lane=int(d['actual_depart_lane']);demand.append(d)
   ve=X.SubElement(r,'vehicle',id=d['vehicle_id'],type='veh',depart=str(float(d['depart_s'])+phase_offset),departLane=str(lane),departSpeed='random');X.SubElement(ve,'route',edges=d['entry_edge']+' '+d['exit_edge'])
  X.ElementTree(r).write(str(self.out/'routes.xml'));csvwrite(self.out/'demand.csv',demand)
  cmd=[str(NATIVE),'--net-file',str(ASSETS/'network.net.xml'),'--route-files',str(self.out/'routes.xml'),'--step-length','0.01','--seed',str(seeds['sumo']),'--begin','0','--end','720','--tripinfo-output',str(self.out/'tripinfo.xml'),'--tripinfo-output.write-unfinished','false','--device.emissions.probability','1','--duration-log.disable','true','--no-step-log','true','--collision.action','warn','--time-to-teleport','-1','--log',str(self.out/'sumo.log')]
  self.started=time.monotonic();self.label=str(self.out);traci.start(cmd,label=self.label,numRetries=2,stdout=(self.out/'stdout.log').open('w'));self.c=traci.getConnection(self.label)
  self.c.trafficlight.setRedYellowGreenState('center0',self.signal.state());self.log=(self.out/'actions.jsonl').open('w');self.snapshot()
 def snapshot(self):
  self.ids=set(self.c.vehicle.getIDList());self.by_lane={l:[] for l in LANES+OUTLANES}
  for v in sorted(self.ids):
   l=self.c.vehicle.getLaneID(v)
   if l in self.by_lane:self.by_lane[l].append(v)
  self.selected={}
  for l in LANES:
   vs=self.by_lane[l]
   if vs:self.selected[l]=min(vs,key=lambda v:(300-self.c.vehicle.getLanePosition(v),v))
  assert len(set(self.selected.values()))==len(self.selected)
 def cav_obs(self,v):
  c=self.c;speed=c.vehicle.getSpeed(v);acc=c.vehicle.getAcceleration(v);dist=c.lane.getLength(c.vehicle.getLaneID(v))-c.vehicle.getLanePosition(v);leader=c.vehicle.getLeader(v,300)
  if leader and leader[0] in self.ids:ls=c.vehicle.getSpeed(leader[0]);head=leader[1];la=c.vehicle.getAcceleration(leader[0])
  else:ls=15+speed;head=300;la=15
  return np.array([dist/300,speed/15,acc/3,(ls-speed)/15,head/300,la/3,self.signal.timer/3,self.signal.phase,int(self.signal.yellow)],dtype=np.float32)
 def tl_obs(self):
  rep=[]
  for l in LANES:
   v=self.selected.get(l)
   rep.append([self.c.vehicle.getSpeed(v)/15,(max(self.c.vehicle.getAcceleration(v),-15)+15)/18,(300-self.c.vehicle.getLanePosition(v))/300,dict(bot0_0=3,right0_0=2,top0_1=6,left1_0=7)[l.rsplit('_',1)[0]]/7] if v else [1,0,1,0])
  x=np.array(rep).T.reshape(-1).tolist()+[len(self.by_lane[l])/40 for l in LANES+OUTLANES]+[self.signal.timer/3,self.signal.phase,int(self.signal.yellow),0 if self.signal.yellow else min(self.signal.age,120)/120]
  assert len(x)==52
  return np.array(x,dtype=np.float32)
 def step(self,tl_action,cav_actions):
  old=dict(self.selected);pre_obs={v:self.cav_obs(v).tolist() for v in old.values()};pre_tl_obs=self.tl_obs().tolist();before=set(old.values());enabled=self.group in ['C30','C40','D','SCRIPT']
  active=before if enabled else set()
  for v in (self.prev-active)&self.ids:self.c.vehicle.setSpeed(v,-1);self.releases+=1
  for v in self.c.simulation.getDepartedIDList():
   if v in self.ids:self.c.vehicle.setSpeedMode(v,25);self.c.vehicle.setLaneChangeMode(v,1621)
  fixed=self.group not in ['B','D','SCRIPT']
  a=int(not self.signal.yellow and self.signal.age>=self.green) if fixed else int(tl_action)
  self.signal.request(a);self.c.trafficlight.setRedYellowGreenState('center0',self.signal.state())
  commands={}
  for l,v in old.items():
   if v not in active:continue
   raw=float(np.asarray(cav_actions[v]).reshape(-1)[0]);assert np.isfinite(raw);acc=float(np.clip(raw,-3,3));speed=self.c.vehicle.getSpeed(v)
   self.c.vehicle.slowDown(v,max(speed+acc,0),.001);self.executions+=1
   commands[v]=dict(lane=l,raw=raw,command=acc,speed=speed,obs=pre_obs[v])
  record=dict(t=self.t,tl_obs=pre_tl_obs,tl_action=int(tl_action),effective_request=a,phase=self.signal.phase,yellow=self.signal.yellow,green_age=self.signal.age,state=self.signal.state(),selected=old,commands=commands)
  self.c.simulationStep();self.t+=1;self.collisions+=self.c.simulation.getCollidingVehiclesNumber();self.teleports+=self.c.simulation.getStartingTeleportNumber();self.signal.advance();self.prev=active;self.snapshot()
  record['inserted']={v:dict(speed=self.c.vehicle.getSpeed(v),lane=self.c.vehicle.getLaneID(v)) for v in self.c.simulation.getDepartedIDList() if v in self.ids}
  record['realized']={v:dict(speed=self.c.vehicle.getSpeed(v),acceleration=self.c.vehicle.getAcceleration(v)) for v in active if v in self.ids}
  rewards={}
  for l,v in old.items():
   vs=list(self.c.lane.getLastStepVehicleIDs(self.c.vehicle.getLaneID(v))) if v in self.ids else [];vs.sort();rewards[v]=lane_reward([self.c.vehicle.getSpeed(x) for x in vs],[self.c.vehicle.getAcceleration(x) for x in vs])
  rewards['TL']=-(sum(len(self.by_lane[l]) for l in LANES)-sum(len(self.by_lane[l]) for l in OUTLANES))/40
  record['rewards']=rewards;record['released_total']=self.releases;self.log.write(json.dumps(record,sort_keys=True)+'\n')
  return rewards,old
 def close(self):
  self.log.close();self.c.close();root=X.parse(str(self.out/'tripinfo.xml')).getroot();trips=root.findall('tripinfo');expected={d['vehicle_id'] for d in table()};ids=[v.get('id') for v in trips];complete=len(ids)==70 and len(set(ids))==70 and set(ids)==expected
  result=dict(phase_offset=self.phase_offset,group=self.group,ssm=self.ssm,seeds=self.seeds,arrived=len(ids),complete=complete,missing_ids=sorted(expected-set(ids)),collisions=self.collisions,teleports=self.teleports,executions=self.executions,releases=self.releases,wall_seconds=time.monotonic()-self.started,native_sha=sha(NATIVE),length=5,emergencyDecel=4.5,accel=3,decel=3)
  if complete:
   km=sum(float(v.get('routeLength')) for v in trips)/1000
   result.update(TT=float(np.mean([float(v.get('duration')) for v in trips])),delay=float(np.mean([float(v.get('duration'))-float(v.get('routeLength'))/15 for v in trips])),timeLoss=float(np.mean([float(v.get('timeLoss')) for v in trips])),route_km=km)
   em=[v.find('emissions') for v in trips]
   if all(x is not None for x in em):result.update(fuel_mg_per_km=sum(float(x.get('fuel_abs')) for x in em)/km,fuel_L_per_100km=sum(float(x.get('fuel_abs')) for x in em)/km/7420,co2_g_per_km=sum(float(x.get('CO2_abs')) for x in em)/1000/km)
  if self.ssm:
   from metrics import ttc
   result.update(ttc(self.out/'ssm.xml'))
  write(self.out/'episode.json',result);return result
