"""RGB actor fields, historical delivered beacon identity only. No oracle field filling."""
import os,math,json,time,xml.etree.ElementTree as ET
from engine import Episode as Proxy,LANES,OUTLANES
from common import B,PROJECT,write
from rpc import RPC
from geometry_identity import Map,Identity,control_identities
import numpy as np

class Episode(Proxy):
 def __init__(self,*args,**kwargs):
  super().__init__(*args,**kwargs)
  self.rgbdir=self.out/'rgb';self.rgbdir.mkdir();assets=kwargs.get('assets',args[7] if len(args)>7 else None)
  # Both geometry and asset network are frozen copies; no vehicle route query.
  lanes={}
  for edge in ET.parse(str(assets/'network.net.xml')).getroot().findall('edge'):
   for lane in edge.findall('lane'):
    if lane.get('id') in LANES+OUTLANES:lanes[lane.get('id')]=dict(shape=[[float(x) for x in p.split(',')] for p in lane.get('shape').split()],width=float(lane.get('width','3.2')),length=float(lane.get('length')))
  self.map=Map(lanes);self.identity=Identity();self.pending_beacons=[];self.rgb_closed=False
  env=dict(os.environ,PYTHONPATH=str(B)+':'+str(B/'TransSimHub'),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
  self.renderer=RPC(['/usr/bin/xvfb-run','-a',os.environ.get('COTV_RENDER_PYTHON', str(PROJECT/'.runtime/render/bin/python')),'-B',str(B/'render_worker.py'),str(self.rgbdir),str(assets/'rgb'),str(self.seeds['lane'])],env,self.out/'renderer.log')
  self.quality=(self.out/'observation_quality.jsonl').open('w');self.render_wall=[]
 def sample(self):
  now=self.tick/100.;truth={};visual={}
  for v in sorted(self.ids):
   xy=list(self.c.vehicle.getPosition(v));angle=self.c.vehicle.getAngle(v);length=self.c.vehicle.getLength(v)
   # Only rendering and separate audit receive these fields; predictor receives RGB pixels only.
   visual[v]=dict(position=xy,heading=angle,length=length,width=self.c.vehicle.getWidth(v),vehicle_type='cav')
   rad=math.radians(angle)
   truth[v]=dict(center=[xy[0]-math.sin(rad)*length/2.,xy[1]-math.cos(rad)*length/2.],lane=self.c.vehicle.getLaneID(v),speed=self.c.vehicle.getSpeed(v),acc=self.c.vehicle.getAcceleration(v))
  start=time.monotonic();result=self.renderer.ask(dict(time=now,vehicles=visual));self.render_wall.append(time.monotonic()-start)
  tracks=result['tracks']
  for tr in tracks:tr.update(self.map.locate(tr['world_xy_m']) or dict(lane=None))
  self.emit('RGB_CALIBRATION',calibration=result['calibration'],image=result['image'])
  confirmed,unpublished=control_identities(self.identity,tracks,LANES,now,now);bytrack={x['track_id']:x['vehicle'] for x in confirmed}
  unpublished_bytrack={x['track_id']:x['vehicle'] for x in unpublished}
  self.pending_beacons=[]
  for v,x in truth.items():
   # GNSS/heading used solely for addressing/association; never actor features.
   payload=dict(cav_id=v,seq=self.tick,generated_s=now,sent_s=now,gnss_xy_m=x['center'],speed_mps=x['speed'],heading_deg=visual[v]['heading'])
   self.radio.submit('BEACON',v,'uav',payload,ttl=2.5)
   self.emit('IDENTITY_BEACON_SENT',payload=payload,receive_s=None)
  by_lane={l:[] for l in LANES+OUTLANES}
  for tr in tracks:
   if tr.get('lane') in by_lane:by_lane[tr['lane']].append(tr)
  rep=[];selected={};cavs={};valid_tl=True
  for lane in LANES:
   candidates=by_lane[lane];tr=min(candidates,key=lambda x:x['distance_m']) if candidates else None
   if tr is None:rep.append([1,0,1,0]);continue
   if tr.get('speed_mps') is None or tr.get('acceleration_mps2') is None:
    valid_tl=False;rep.append([1,0,1,0]);continue
   rep.append([tr['speed_mps']/15.,(max(tr['acceleration_mps2'],-15)+15)/18.,tr['distance_m']/300.,dict(bot0_0=3,right0_0=2,top0_1=6,left1_0=7)[lane.rsplit('_',1)[0]]/7.])
   vehicle=bytrack.get(tr['track_id'])
   if vehicle is None:continue
   ahead=[x for x in candidates if x['distance_m']<tr['distance_m']]
   # Nearest selected car usually has its leader beyond stopline. No route truth: union
   # of legal visible continuations is ambiguous if occupied. Conservatively UNKNOWN.
   if ahead:
    front=max(ahead,key=lambda x:x['distance_m'])
    if front.get('speed_mps') is None or front.get('acceleration_mps2') is None:continue
    info=dict(leader_status='PRESENT',leader_speed=front['speed_mps'],gap=max(0.,tr['distance_m']-front['distance_m']-5.),leader_acc=front['acceleration_mps2'])
   else:
    # All beyond-entry vehicles form a conservative superset of legal continuations.
    # CLEAR only when this entire visible superset is empty. No hidden path inference.
    beyond=[x for x in tracks if x.get('lane') not in LANES or x.get('distance_m',0.)<=4.]
    if beyond:self.emit('CAV_UNKNOWN_FRONT',track=tr['track_id'],vehicle=vehicle);continue
    info=dict(leader_status='CLEAR',leader_speed=None,gap=300.,leader_acc=15.)
   selected[lane]=vehicle;cavs[vehicle]=dict(lane=lane,dist=tr['distance_m'],**info)
  frame=dict(source_tick=self.tick,selected=selected,cavs=cavs,tl_vehicle=np.array(rep).T.reshape(-1).tolist()+[len(by_lane[l])/40. for l in LANES+OUTLANES],coverage='rendered_RGB_full_map_conservative_front',valid_tl=valid_tl)
  self.queue.send(self.tick,self.delay,'TL_FRAME',frame);self.queue.send(self.tick,self.delay,'CAV_FRAME',frame);self.emit('UAV_SAMPLE',frame=frame)
  # Offline audit only: nearest-truth matching never returns a value to controller.
  pairs=[]
  for tr in tracks:
   ds=sorted((math.hypot(tr['world_xy_m'][0]-x['center'][0],tr['world_xy_m'][1]-x['center'][1]),v) for v,x in truth.items())
   match=ds[0] if ds and ds[0][0]<=2. else None
   pairs.append(dict(track=tr,match=match,associated=bytrack.get(tr['track_id']),unpublished_identity=unpublished_bytrack.get(tr['track_id']),identity_scope='controllable_approach_only',truth=truth.get(match[1]) if match else None))
  front_audit=[]
  for v,info in cavs.items():
   native=self.c.vehicle.getLeader(v,300)
   front_audit.append(dict(vehicle=v,rgb=info,native_leader=list(native) if native else None,false_clear=info['leader_status']=='CLEAR' and bool(native)))
  audit=dict(front_audit=front_audit,time=now,n_truth=len(truth),n_detections=len(tracks),truth=truth,pairs=pairs,calibration=result['calibration'],render_wall=self.render_wall[-1])
  self.quality.write(json.dumps(audit)+'\n');self.quality.flush()
  for x in pairs:
   if x['associated'] is not None and (x['match'] is None or x['associated']!=x['match'][1]):raise RuntimeError('observation gate: confirmed identity mismatch; preserved audit')
 def tl_decide(self,f):
  if not f.get('valid_tl',False):
   self.emit('TL_HOLD_MISSING_RGB_KINEMATICS');return
  return super().tl_decide(f)
 def finish(self):
  self.renderer.close();self.quality.close();self.rgb_closed=True
  r=super().finish();r.update(observation_backend='TransSimHub_rendered_RGB_palette_detector_tracker',rgb_render_wall_seconds=sum(self.render_wall),identity='prior_delivered_ID_GNSS_beacons_3confirm_controllable_approach_only',camera=[300,300,450]);write(self.out/'episode.json',r);return r
 def abort(self):
  if hasattr(self,'renderer') and not self.rgb_closed:
   self.renderer.close();self.quality.close();self.rgb_closed=True
  super().abort()
