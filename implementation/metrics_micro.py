"""SSM directed 1s samples plus unordered continuous .01s events, TTC<=3."""
import xml.etree.ElementTree as X

def aggregate(records,end=720):
 pairs={};directed=0;strict=0;raw=0;offgrid=0
 for ego,foe,t,v in records:
  if not (0<=t<end) or v>3 or v<0:continue
  tick=int(round(t*100));assert abs(t-tick/100.)<1e-5
  raw+=1
  if tick%100==0:directed+=1;strict+=int(v<3)
  else:offgrid+=1
  pair=tuple(sorted([ego,foe]));key=(pair,tick);pairs[key]=min(v,pairs.get(key,float('inf')))
 times={}
 for pair,tick in pairs:times.setdefault(pair,[]).append(tick)
 events=0
 for ts in times.values():
  ts.sort();events+=sum(i==0 or t>ts[i-1]+1 for i,t in enumerate(ts))
 return dict(ttc_original_directed_le3=directed,ttc_original_directed_lt3=strict,ttc_deduplicated_events=events,ttc_exposure_seconds=len(pairs)*.01,ttc_hf_directed_samples=raw,ttc_offgrid_samples=offgrid,ttc_pair_ticks=len(pairs))

def ttc(path,end=720):
 def records():
  for event,e in X.iterparse(str(path),events=['end']):
   if e.tag!='conflict':continue
   time=e.find('timeSpan');val=e.find('TTCSpan')
   if time is not None and val is not None:
    ts=time.get('values','').split();vs=val.get('values','').split();assert len(ts)==len(vs)
    for t,v in zip(ts,vs):
     try:yield e.get('ego'),e.get('foe'),float(t),float(v)
     except ValueError:continue
   e.clear()
 return aggregate(records(),end)
