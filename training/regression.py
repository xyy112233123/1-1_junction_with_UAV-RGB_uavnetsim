"""Repeatable tiny regression; never invokes train or learn_on_batch."""
import subprocess
from common import *
from metrics import ttc
root=Path(sys.argv[1]);root.mkdir(parents=True,exist_ok=False)
for group in ['A30','A40','D']:
 for enabled in [False,True]:
  dest=root/(group+('_on' if enabled else '_off'))
  cmd=[str(PROJECT/'tools/cav_ppo/run_online.sh'),'--evaluation-entry',str(B/'entry.py'),'--output',str(dest),'--group',group]+(['--ssm'] if enabled else [])
  with (root/(dest.name+'.console.log')).open('w') as f:subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,check=True)
 a=root/(group+'_off');b=root/(group+'_on')
 def trips(path):
  import xml.etree.ElementTree as X
  return {v.get('id'):({k:x for k,x in v.attrib.items() if k!='devices'},[(c.tag,c.attrib) for c in v]) for v in X.parse(str(path/'tripinfo.xml')).getroot().findall('tripinfo')}
 assert trips(a)==trips(b),group+' tripinfo mismatch'
 assert (a/'actions.jsonl').read_bytes()==(b/'actions.jsonl').read_bytes(),group+' action mismatch'
 for p in [a,b]:
  result=json.loads((p/'episode.json').read_text());assert result['complete'] and not result['collisions'] and not result['teleports']
 rows=[]
 for p in [a,b]:
  result=json.loads((p/'episode.json').read_text());rows.append(result)
 write(root/(group+'_regression.json'),dict(passed=True,tripinfo_numeric_and_other_attributes_equal=True,excluded_metadata=['tripinfo.devices: SSM enabled device label'],actions_equal=True,episodes=rows))
write(root/'RESULT.json',dict(passed=True,groups=['A30','A40','D'],episodes=6,learning_steps=0))
