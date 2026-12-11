"""Integer-tick delivery, source-time TTLs and atomic lane lease replacement."""
import heapq,copy
class Queue:
 def __init__(self):self.q=[];self.serial=0
 def send(self,now,delay,kind,payload):
  assert delay>=0
  self.serial+=1;heapq.heappush(self.q,(now+delay,self.serial,kind,copy.deepcopy(payload)))
 def pop(self,now):
  while self.q and self.q[0][0]<=now:
   tick,serial,kind,payload=heapq.heappop(self.q);assert tick==now,'missed delivery';yield kind,payload
class Leases:
 def __init__(self):self.epoch=-1;self.frame=None;self.mapping={}
 def replace(self,frame):
  if frame['source_tick']<=self.epoch:return False
  assert len(set(frame['selected'].values()))==len(frame['selected'])
  self.epoch=frame['source_tick'];self.frame=frame;self.mapping=dict(frame['selected']);return True
 def valid(self,now):return self.frame is not None and now<self.epoch+170 and now<self.epoch+200

def target_speed(v,a,dt=.01,vmax=15):
 return min(vmax,max(0.,v+max(-3.,min(3.,a))*dt))

class Signal:
 def __init__(self,states):self.states=states;self.phase=0;self.yellow=False;self.timer=0.;self.age=0.;self.yellow_until=None;self.green_since=0
 def advance(self,tick):
  if self.yellow and tick>=self.yellow_until:
   self.yellow=False;self.green_since=self.yellow_until;self.timer=0.;self.yellow_until=None
  if self.yellow:self.timer=(tick-(self.yellow_until-300))/100.;self.age=0.
  else:self.timer=0.;self.age=(tick-self.green_since)/100.
 def request(self,a,tick):
  if not self.yellow and int(a):
   self.phase=1-self.phase;self.yellow=True;self.timer=0.;self.age=0.;self.yellow_until=tick+300;return True
  return False
 def state(self):return self.states[str(1-self.phase)].replace('G','y').replace('g','y') if self.yellow else self.states[str(self.phase)]
 def fields(self):return [self.timer/3.,self.phase,int(self.yellow)]
