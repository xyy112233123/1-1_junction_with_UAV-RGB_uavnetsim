"""Isolated real ExternalSession. Payloads delivered only from native terminal events."""
import sys,json,traceback,logging,random
from pathlib import Path
B=Path(__file__).resolve().parent
sys.path=[str(B/'UavNetSim')]+[p for p in sys.path if Path(p or '.').resolve()!=B]
wire=sys.stdout;sys.stdout=sys.stderr
session=None;pending={};serial=0;logs=[]
try:
 from simulator.external import ExternalSession
 from utils import config
 for line in sys.stdin:
  row=json.loads(line);op=row['op']
  if op=='close':break
  if op=='init':
   out=Path(row['output']);events=(out/'radio_events.jsonl').open('w');terminal=(out/'radio_results.jsonl').open('w');logs=[events,terminal]
   config.LOGGING_LEVEL=logging.ERROR;logging.getLogger().setLevel(logging.ERROR);random.seed(row['seed'])
   nodes=[dict(name=n,role='drone' if n=='uav' else 'rsu' if n=='tl' else 'vehicle',position=p) for n,p in row['positions'].items()]
   session=ExternalSession(nodes,channel_mode='a2a',scene_path=str(B/'radio_scene/scene.xml'),seed=row['seed'],tx_power_w=.1,dynamic=True,max_active_nodes=128,max_lifetime_nodes=256,max_session_messages=1000000)
   import importlib.metadata as md
   result=dict(backend='UavNetSim.ExternalSession',sys_path=sys.path,module_files={n:getattr(m,'__file__',None) for n,m in sys.modules.items() if n in ['simulator.external','phy.channel','phy.a2a','utils.config']},dependencies={n:md.version(n) for n in ['simpy','numpy','shapely','pydantic']},config={k:getattr(config,k) for k in ['TRANSMITTING_POWER','CARRIER_FREQUENCY','BIT_RATE','SINR_THRESHOLD_DB','LOS_A2A_MODEL','NLOS_A2A_MODEL'] if hasattr(config,k)})
  elif op=='submit':
   serial+=1;mid='cotv:%d'%serial;accepted=row['source'] in session.names and row['destination'] in session.names
   payload=row['payload'];length=max(64,len(json.dumps(payload,separators=(',',':')).encode('utf8')));assert length<=65536
   item=dict(message_id=mid,kind=row['kind'],source=row['source'],destination=row['destination'],source_tick=row['tick'],payload=payload,length_bytes=length)
   if accepted:
    session.submit(mid,row['source'],row['destination'],length,row['ttl'],direct_only=False);pending[mid]=item
   result=dict(accepted=accepted,message_id=mid,length_bytes=length)
  elif op=='advance':
   response=session.advance(row['tick']/100.,row['positions'],include_snapshot=False);records=[]
   assert response['event_gap']==0,'radio event log overflow'
   for x in response['radio_events']:events.write(json.dumps(x)+'\n')
   for x in response['results']:
    item=pending.pop(x['message_id']);item.update(result=x);terminal.write(json.dumps(item)+'\n');records.append(item)
   result=dict(records=records,profile=response['profile'],event_gap=response['event_gap'])
  elif op=='power':result=session.set_power(row['power'])
  else:raise ValueError(op)
  wire.write(json.dumps(dict(ok=True,**result))+'\n');wire.flush()
except BaseException:
 traceback.print_exc();wire.write(json.dumps(dict(ok=False,error=traceback.format_exc()))+'\n');wire.flush()
finally:
 if session is not None:session.close()
 for f in logs:f.close()
