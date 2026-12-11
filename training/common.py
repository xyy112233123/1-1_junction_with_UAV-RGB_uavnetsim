import csv,hashlib,json,os,sys
from pathlib import Path
B=Path(__file__).resolve().parent
PROJECT=Path(__file__).resolve().parents[1]
SNAP=B/'flow_snapshot'
sys.path=[p for p in sys.path if p!='/usr/share/sumo/tools']
# Import only the copied Flow tree, not mutable project sources.
sys.path.insert(0,str(B));sys.path.insert(0,str(SNAP.parent))
# Snapshot is stored as flow_snapshot; alias its original package name via path spec.
import importlib.util
spec=importlib.util.spec_from_file_location('flow',str(SNAP/'__init__.py'),submodule_search_locations=[str(SNAP)])
flow=importlib.util.module_from_spec(spec);sys.modules['flow']=flow;spec.loader.exec_module(flow)
CONFIG=json.loads((B/'training_config.json').read_text())
NATIVE=Path(os.environ.get('COTV_SUMO', str(PROJECT/'native/bin/sumo')))
NETCONVERT=Path(os.environ.get('COTV_NETCONVERT', '/usr/bin/netconvert'))
EXPECTED_SHA='7b39fe78f8d117ccceeae4a527ddec3d00d306fc9fb155eb0d982a085e6da744'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,x):
 p=Path(p);tmp=p.with_name('.'+p.name+'.'+str(os.getpid())+'.tmp');tmp.write_text(json.dumps(x,ensure_ascii=False,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');os.replace(str(tmp),str(p))
def table():
 with (B/'demand_schedule.csv').open() as f:return list(csv.DictReader(f))
def csvwrite(p,rows):
 with Path(p).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
