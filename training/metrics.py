from collections import defaultdict
from common import *
import xml.etree.ElementTree as X

def ttc(path):
 directed_le=0;directed_lt=0;late=0;pairticks={}
 for c in X.parse(str(path)).getroot().findall('conflict'):
  ts=c.find('timeSpan');vs=c.find('TTCSpan')
  if ts is None or vs is None:continue
  times=ts.get('values','').split();values=vs.get('values','').split();assert len(times)==len(values)
  pair=tuple(sorted([c.get('ego'),c.get('foe')]))
  for t,v in zip(times,values):
   if v=='NA':continue
   t=float(t);v=float(v)
   if v<=3:directed_le+=1;late+=int(t>=720)
   if v<3:directed_lt+=1
   if 0<=t<720:pairticks[(pair,t)]=min(v,pairticks.get((pair,t),float('inf')))
 def aggregate(inclusive):
  ticks=defaultdict(list)
  for (pair,t),v in pairticks.items():
   if v<3 or (inclusive and v==3):ticks[pair].append(t)
  events=0;n=0
  for values in ticks.values():
   values.sort();n+=len(values);events+=sum(i==0 or t-values[i-1]>1.000001 for i,t in enumerate(values))
  return events,n
 le,leexp=aggregate(True);lt,ltexp=aggregate(False)
 return dict(ttc_original_directed_le3=directed_le,ttc_directed_lt3=directed_lt,ttc_le3_dedup_events=le,ttc_lt3_dedup_events=lt,ttc_le3_exposure_s=leexp,ttc_lt3_exposure_s=ltexp,original_samples_at_or_after_720=late)
if __name__=='__main__':
 for s in sys.argv[1:]:print(s,json.dumps(ttc(Path(s))))
